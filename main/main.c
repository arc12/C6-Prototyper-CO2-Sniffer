#include <stdio.h>
#include "string.h"
#include "float.h"
#include "esp_log.h"
#include "esp_check.h"
#include "freertos/FreeRTOS.h"
#include "driver/uart.h"
#include "hal/uart_types.h"
#include "driver/gpio.h"
#include "app_settings.h"
#include "c6_prototyper_core.h"
#include "gpio_core_config.h"
#include "core_utils.h"
#include "ap_server.h"
#include "data_logger.h"
#include "app_logger.h"
#include "sys_logger.h"

#include "scd4x.h"

// UART Commands are simply short location codes, well within the allocated buffer. Must be at least 2 bytes longer than LOC_CODE_SIZE
#define CMD_BUFF_SIZE 16
char cmd[CMD_BUFF_SIZE];

extern bool start_ap_server_flag;  // in core
extern uint16_t cal_warmup_s;  // in scd4x

static const char* TAG = "Main";
static QueueHandle_t uart0_queue;

// Settings local variables.
uint16_t fan_dur_s;  // induction fan duration (s)
uint16_t wait_dur_s;  // wait time after induction (s)
uint16_t n_samples;  // number of CO2 samples per measurement
float rd_threshold_pc;  // relative deviation threshold to accept measurement (%)
uint16_t max_tries;  // max number of measurements above threshold

/* Data Logging - Structure and Functions */
// For neatness (at least) make the slot size so that a whole number of units fills a 4k page.
#define DATA_SLOT_SIZE 32
#define LOC_CODE_SIZE 11  // size including NULL
// The logging struct may be shorter than the slot size
struct data_unit_s {
    uint32_t timestamp;
    int16_t co2_min;
    int16_t co2_max;
    float co2_mean;
    float co2_rd_pc;
    float temp;
    char loc_code[LOC_CODE_SIZE];
    uint8_t ix;  // repeat counter
} typedef data_unit_t;
typedef union {
    data_unit_t struct_rep;
    uint8_t raw_rep[DATA_SLOT_SIZE];
} data_unit;

uint8_t data_unit_size = sizeof(data_unit_t);  // No of bytes written/read per record - may be less than DATA_SLOT_SIZE
uint8_t data_slot_size = DATA_SLOT_SIZE;  // Unit of increment of address per record.



// For CSV emitter in HTTP response. This is a callback to format one record (as raw bytes) to one row of csv
// NB: column order MUST be consistent across heading and data
size_t format_record(uint8_t bytes[], char* formatted, size_t buff_size, bool as_csv){
    size_t str_len;
    if (bytes == NULL){
        // heading
        str_len = snprintf(formatted, buff_size, "timestamp,ix,co2_min,co2_mean,co2_max,co2_rd_pc,temp,loc_code\n");
    } else {
        data_unit record;
        memcpy(&record.raw_rep, bytes, data_unit_size);
        
        // take account of possible missing values - signalled by -MAX_FLT - (and apply dp formatting)
        char s_co2_min[8];
        char s_co2_mean[10];
        char s_co2_max[8];
        char s_co2_rd_pc[8];
        char s_temp[8];
        const char* missing_val = (as_csv)?"":"?";  // "" for missing data if CSV else "?"
        int16_to_string_guarded(s_co2_min, 8, record.struct_rep.co2_min, "%u", missing_val);
        float_to_string_guarded(s_co2_mean, 8, record.struct_rep.co2_mean, "%.1f", missing_val);
        int16_to_string_guarded(s_co2_max, 8, record.struct_rep.co2_max, "%u", missing_val);
        float_to_string_guarded(s_co2_rd_pc, 8, record.struct_rep.co2_rd_pc, "%.1f", missing_val);
        float_to_string_guarded(s_temp, 8, record.struct_rep.temp, "%.3f", missing_val);
        
        if (as_csv){
            str_len = snprintf(formatted, buff_size, "%lu,%u,%s,%s,%s,%s,%s,%s\n", record.struct_rep.timestamp, record.struct_rep.ix,
                 s_co2_min, s_co2_mean, s_co2_max, s_co2_rd_pc, s_temp, record.struct_rep.loc_code);
        } else {
            // Version for user-facing format of one record from datalog
            str_len = snprintf(formatted, buff_size, "@%s: Timestamp=%lu, ix=%u, CO2/ppm: min=%s, mean=%s, max=%s, CO2 RD=%s%%, T=%sC\n",
                record.struct_rep.loc_code, record.struct_rep.timestamp, record.struct_rep.ix, s_co2_min, s_co2_mean, s_co2_max, s_co2_rd_pc, s_temp);
        }
    }
    return (str_len + 1 < buff_size)?str_len:buff_size;
}

// Extract the timestamp (return value) and generate a formatted version from the raw record bytes. Timestamp usually the first 4 bytes but this is not assumed.
uint32_t time_of_record(uint8_t bytes[], char* formatted, size_t buff_size, bool for_filename){
    data_unit record;
    memcpy(&record.raw_rep, bytes, data_unit_size);
    time_t ts = record.struct_rep.timestamp;

    return format_timestamp(ts, formatted, buff_size, for_filename);
}

// Create formatted text for a live reading. This will be the last value determined by the sensor, without any wait for a fresh conversion
// Returns void; sensor failure should be reported in the formatted strings and should have been logged by each sensor read fn
void live_reading(char *msgbuff, size_t msgbuff_len, bool for_html){
    const char* prefix = for_html?"<p>":"";
    const char* suffix = for_html?"</p>":"";
    
    float temp;
    int16_t co2_ppm;    
    esp_err_t err = scd4x_read_single(&co2_ppm, &temp);

    size_t index = snprintf(msgbuff, msgbuff_len, "%sLatest values:%s\n", prefix, suffix);

    if (err == ESP_OK){
        // take account of possible missing values (and apply dp formatting).
        // this is likely to be redundant fuss as it is unlikely that individual data items will be missing and err still OK
        char s_co2_ppm[8];
        char s_temp[8];
        int16_to_string_guarded(s_co2_ppm, 8, co2_ppm, "%i", "NA");
        float_to_string_guarded(s_temp, 8, temp, "%.2f", "NA");

        snprintf(&msgbuff[index], (index < msgbuff_len)?msgbuff_len-index:0, "%sCO2 = %sppm, Temp = %sC%s", prefix, s_co2_ppm, s_temp, suffix);
    } else {
        snprintf(&msgbuff[index], (index < msgbuff_len)?msgbuff_len-index:0, "%sSCD4x: %s%s", prefix, esp_err_to_name(err), suffix);
    }
    app_logger_store();
}

/* Settings for web access */
// First stuff for main
// List of storage keys. Max 15 chars
#define MAIN_N_SETTINGS 5
const char* main_settings_available[MAIN_N_SETTINGS] = {"FAN_DUR", "WAIT_DUR", "N_SAMPLES", "RD_THR", "MAX_TRIES"}; // see .n_settings, below

// fn to load local variables from NVS or default
void main_load_settings(){
	ESP_LOGD(TAG, "Reading Settings");
	setting_get_uint16("FAN_DUR", &fan_dur_s, 5);
	setting_get_uint16("WAIT_DUR", &wait_dur_s, 30);
	setting_get_uint16("N_SAMPLES", &n_samples, 5);
	setting_get_float("RD_THR", &rd_threshold_pc, 10.0);
	setting_get_uint16("MAX_TRIES", &max_tries, 5);
}

// fn to get a string version of the local value and the original (aka default) - for web server
void main_setting_get_str(const char* key, char* current, char* original){
	if (strcmp(key, "FAN_DUR") == 0){
		snprintf(current, SETTINGS_CO_BUFF_LEN, "%u", fan_dur_s);
		snprintf(original, SETTINGS_CO_BUFF_LEN, "%u", 5);
	} else 	if (strcmp(key, "WAIT_DUR") == 0){
		snprintf(current, SETTINGS_CO_BUFF_LEN, "%u", wait_dur_s);
		snprintf(original, SETTINGS_CO_BUFF_LEN, "%u", 30);
	} else 	if (strcmp(key, "N_SAMPLES") == 0){
		snprintf(current, SETTINGS_CO_BUFF_LEN, "%u", n_samples);
		snprintf(original, SETTINGS_CO_BUFF_LEN, "%u", 5);
	} else 	if (strcmp(key, "RD_THR") == 0){
		snprintf(current, SETTINGS_CO_BUFF_LEN, "%.1f", rd_threshold_pc);
		snprintf(original, SETTINGS_CO_BUFF_LEN, "%.1f", 10.0);
	} else 	if (strcmp(key, "MAX_TRIES") == 0){
		snprintf(current, SETTINGS_CO_BUFF_LEN, "%u", max_tries);
		snprintf(original, SETTINGS_CO_BUFF_LEN, "%u", 5);
	} else {
		current = NULL;
		original = NULL;
	}
}

// fn to take string form of setting from webserver and store to local variable and NVS
esp_err_t main_setting_store_str(const char* key, char * value){
	esp_err_t err = ESP_ERR_INVALID_ARG;  // for if no case is matched

	if (strcmp(key, "FAN_DUR") == 0){
		err = setting_store_uint16(key, value, &fan_dur_s);
	} else if (strcmp(key, "WAIT_DUR") == 0){
		err = setting_store_uint16(key, value, &wait_dur_s);
	} else if (strcmp(key, "N_SAMPLES") == 0){
		err = setting_store_uint16(key, value, &n_samples);
	} else if (strcmp(key, "RD_THR") == 0){
		err = setting_store_float(key, value, &rd_threshold_pc);
	} else if (strcmp(key, "MAX_TRIES") == 0){
		err = setting_store_uint16(key, value, &max_tries);
	}
	return err;
}

const app_settings_source_t main_ass = {
	.source_code="MAIN",
	.source_name="Main",
	.settings_available_ptr=main_settings_available,
	.n_settings=MAIN_N_SETTINGS,
	.settings_get_str_fn=main_setting_get_str,
	.settings_store_str_fn=main_setting_store_str,
	.config_report=NULL  // can use this to report compilation KConfig settings via web server config dump page
};

#define APP_SETTINGS_N_COMPONENTS 3
app_settings_source_t app_settings_sources[APP_SETTINGS_N_COMPONENTS];  // A bit hacky? Use extern in http_server.c to get this.
uint8_t app_settings_sources_size = APP_SETTINGS_N_COMPONENTS;  // sizeof(app_settings_sources) / sizeof(app_settings_source_t);

void measurement_protocol(char *loc_code){
    loc_code[LOC_CODE_SIZE - 1] = 0;  // forced truncation if required

    uart_write_bytes(UART_NUM_0, loc_code, strlen(loc_code));

    char buff[128];

    // Fan and wait
    snprintf(buff, sizeof(buff), ": fan (%us)", fan_dur_s);
    uart_write_bytes(UART_NUM_0, buff, strlen(buff));
    gpio_set_level(CONFIG_FAN_GPIO, 1);
    vTaskDelay(1000 * fan_dur_s / portTICK_PERIOD_MS);
    gpio_set_level(CONFIG_FAN_GPIO, 0);
    snprintf(buff, sizeof(buff), "; wait (%us)\n", wait_dur_s);
    uart_write_bytes(UART_NUM_0, buff, strlen(buff));
    vTaskDelay(1000 * wait_dur_s / portTICK_PERIOD_MS);

    time_t now;
    data_unit_t record;
    strncpy(record.loc_code, loc_code, LOC_CODE_SIZE);

    uint8_t ix = 1;

    while (ix < max_tries){
        // announce a try
        uart_write_bytes(UART_NUM_0, "> ", 2);

        time(&now);
        record.timestamp = (uint32_t) now;
        record.ix = ix;
        ESP_LOGD(TAG, "Measurement iteration #%u", ix);
        esp_err_t err = scd4x_read_multiple(n_samples, &record.co2_min, &record.co2_mean, &record.co2_max, &record.co2_rd_pc, &record.temp);
        if (err == ESP_OK){
            err = write_record(&record);
            // TODO FIX this - currently format_record copies the bytes into another struct before formatting (fine for extract from Flash) but inelegant for current case
            size_t index = format_record((uint8_t *)(&record), buff, sizeof(buff), false);
            uart_write_bytes(UART_NUM_0, buff, index);
        } else {
            //  write  error msg to UART
        }

        app_logger_store();

        if (record.co2_rd_pc < rd_threshold_pc) break;  // success!

        ix++;
    }

    if (ix == max_tries) {
        snprintf(buff, sizeof(buff), "Failed to meet convergence threshold (RD/%% = %.3f vs %.3f).\n", record.co2_rd_pc, rd_threshold_pc);
    } else {
        snprintf(buff, sizeof(buff), "Converged (RD = %.2f%%).\n", record.co2_rd_pc);
    }
    uart_write_bytes(UART_NUM_0, buff, strlen(buff));

}


/* static void uart_event_task(void *pvParameters)
{
    uart_event_t event;
    size_t buffered_size;
    uint8_t* dtmp = (uint8_t*) malloc(RD_BUF_SIZE);
    assert(dtmp);
    for (;;) {
        //Waiting for UART event.
        if (xQueueReceive(uart0_queue, (void *)&event, (TickType_t)portMAX_DELAY)) {
            bzero(dtmp, RD_BUF_SIZE);
            ESP_LOGI(TAG, "uart[%d] event:", EX_UART_NUM);
            switch (event.type) {
            //Event of UART receiving data
            //We'd better handler data event fast, there would be much more data events than other types of events. If we take too much time on data event, the queue might be full.
            case UART_DATA:
                ESP_LOGI(TAG, "[UART DATA]: %d", event.size);
                uart_read_bytes(EX_UART_NUM, dtmp, event.size, portMAX_DELAY);
                ESP_LOGI(TAG, "[DATA EVT]:");
                uart_write_bytes(EX_UART_NUM, (const char*) dtmp, event.size);
                break;
            //Event of HW FIFO overflow detected
            case UART_FIFO_OVF:
                ESP_LOGI(TAG, "hw fifo overflow");
                // If fifo overflow happened, you should consider adding flow control for your application.
                // The ISR has already reset the rx FIFO,
                // As an example, we directly flush the rx buffer here in order to read more data.
                uart_flush_input(EX_UART_NUM);
                xQueueReset(uart0_queue);
                break;
            //Event of UART ring buffer full
            case UART_BUFFER_FULL:
                ESP_LOGI(TAG, "ring buffer full");
                // If buffer full happened, you should consider increasing your buffer size
                // As an example, we directly flush the rx buffer here in order to read more data.
                uart_flush_input(EX_UART_NUM);
                xQueueReset(uart0_queue);
                break;
            //Event of UART RX break detected
            case UART_BREAK:
                ESP_LOGI(TAG, "uart rx break");
                break;
            //Event of UART parity check error
            case UART_PARITY_ERR:
                ESP_LOGI(TAG, "uart parity error");
                break;
            //Event of UART frame error
            case UART_FRAME_ERR:
                ESP_LOGI(TAG, "uart frame error");
                break;
            //UART_PATTERN_DET
            case UART_PATTERN_DET:
                uart_get_buffered_data_len(EX_UART_NUM, &buffered_size);
                int pos = uart_pattern_pop_pos(EX_UART_NUM);
                ESP_LOGI(TAG, "[UART PATTERN DETECTED] pos: %d, buffered size: %d", pos, buffered_size);
                if (pos == -1) {
                    // There used to be a UART_PATTERN_DET event, but the pattern position queue is full so that it can not
                    // record the position. We should set a larger queue size.
                    // As an example, we directly flush the rx buffer here.
                    uart_flush_input(EX_UART_NUM);
                } else {
                    uart_read_bytes(EX_UART_NUM, dtmp, pos, 100 / portTICK_PERIOD_MS);
                    uint8_t pat[PATTERN_CHR_NUM + 1];
                    memset(pat, 0, sizeof(pat));
                    uart_read_bytes(EX_UART_NUM, pat, PATTERN_CHR_NUM, 100 / portTICK_PERIOD_MS);
                    ESP_LOGI(TAG, "read data: %s", dtmp);
                    ESP_LOGI(TAG, "read pat : %s", pat);
                }
                break;
            //Others
            default:
                ESP_LOGI(TAG, "uart event type: %d", event.type);
                break;
            }
        }
    }
    free(dtmp);
    dtmp = NULL;
    vTaskDelete(NULL);
}
*/




void app_main(void)
{
    // Logging levels - Generic set in LOG_DEFAULT_LEVEL is expected to be WARN and LOG_MAXIMUM_LEVEL to DEBUG (the latter allows runtime mutation to DEBUG).
    // C6 prototyper (ie not ESP-IDF) components set overrides according to KConfig in their xxxx_init()
    #ifdef CONFIG_MAIN_LOG_LEVEL
    esp_log_level_set(TAG, CONFIG_MAIN_LOG_LEVEL);
    #else
    esp_log_level_set(TAG, ESP_LOG_WARN);
    #endif

    core_ao_init();  // always on

    gpio_set_direction(CONFIG_FAN_GPIO, GPIO_MODE_OUTPUT);
    gpio_set_level(CONFIG_FAN_GPIO, 0);
    
    main_load_settings();

    init_data_logger(data_unit_size, data_slot_size);
    // http_server_attach_data_interface(format_record, time_of_record, live_reading);  

    // Configurable settings (via web server). Ordering here -> UI order.
    app_settings_sources[0] = core_ass;
    app_settings_sources[1] = main_ass;
    app_settings_sources[2] = scd4x_ass;

    scd4x_init_continuous(false);  // high performance mode

    app_logger_store();

    // UART for commands (expect via BLE adapter in practice). Fixed to UART0 at 9600.
    bool uart_initialised = false;
    uart_config_t uart_config = {
        .baud_rate = 115200,
        .data_bits = UART_DATA_8_BITS,
        .parity    = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .rx_flow_ctrl_thresh = 0,
        .source_clk = UART_SCLK_DEFAULT,
    };
    esp_err_t err = uart_driver_install(UART_NUM_0, 130, 0, 0, NULL, 0);  // RX ring buffer must be larger than HW (which is 128 for HP Core UARTs)
    if (err == ESP_OK) err = uart_param_config(UART_NUM_0, &uart_config);
    uart_initialised = (err == ESP_OK);
    if (uart_initialised){
        strcpy(cmd, "Ready!\n");
        uart_write_bytes(UART_NUM_0, cmd, strlen(cmd));
    } else {
        ESP_LOGE(TAG, "Uart init %s", esp_err_to_name(err));
        app_logger_store();
    }

    // first param is usually the do-work callback, but this is all done below. Others are needed by WS-driven UI.
    core_set_data_callbacks(NULL, format_record, time_of_record, live_reading);
    
    // This is essentially what appears in core_ao_activity() but "broken into" to allow for the sampling protocol
    // ie the operating loop is all here.
    // Check to start up the SoftAP and web-server if the time is not set (to allow it to be set and block work until it is).
    time_t now;
    time(&now);
    start_ap_server_flag |= (now < 1750594779);
    bool do_selfcheck = true;

    while (true){
        
        // self-check Vin
        #if defined CONFIG_CORE_VIN_MONITOR
        if (do_selfcheck){  // on first run and after each measurement
            ESP_LOGD(TAG, "Self-checking");
            char msgbuff[100] = "";
            float v_in;
            selfcheck_vin(&v_in, msgbuff, sizeof(msgbuff), false);  // msgbuff shows err if any
            ESP_LOGI(TAG, "%s", msgbuff);
            bool battery_low = ((int)(v_in * 1000) < CONFIG_CORE_VIN_MINIMUM_MV);
            if (battery_low & (v_in > 0.0)) {  // extra guard to avoid shutdown under error conditions.
                ESP_LOGW(TAG, "Low battery => entering sleep without timer wakeup.");
                scd4x_standby();
                app_logger_store();
                vTaskDelay(2);  // allow any log messages to propagate to ringbuf
                esp_deep_sleep_start();
            }
            app_logger_store();
            do_selfcheck = false;

            write_syslog_float_float(now, SYSLOG_RTYPE_SELFCHECK, v_in, 0.0);
        }
        #endif

        // AP start if GPIO interrupt recorded and wait until webserver exit/inactivity before resuming normal looping
        if (start_ap_server_flag) {
            begin_ap_server();
            // if (ws_start_callback != NULL) ws_start_callback();
            gpio_set_level(GPIO_ACTIVE_LED, 1);
            ESP_LOGI(TAG, "Checking for SoftAP/WS inactivity.");
            while (true){
                time(&now);
                bool timeout = (now - ap_last_event_time) > CONFIG_CORE_AP_ACTIVITY_TIMEOUT_SECONDS;
                if (timeout || (ap_last_event_code == 'D') || (ap_last_event_code == 'Q') || (ap_last_event_code == 'S')){
                    char reason = (timeout)?'T':ap_last_event_code;
                    // if (ws_stop_callback != NULL) ws_stop_callback();
                    ESP_LOGI(TAG, "Webserver inactivity/quit (%c).", reason);
                    if (ap_last_event_code == 'S') {
                        ESP_LOGI(TAG, "User action => entering sleep without timer wakeup.");
                        scd4x_standby();
                        end_ap_server();  // AP tear-down required to keep sleep current low
                        app_logger_store();
                        vTaskDelay(2);  // allow any log messages to propagate to ringbuf
                        esp_deep_sleep_start();
                    }
                    break;
                }
                app_logger_store();
                vTaskDelay(200 / portTICK_PERIOD_MS);
            }
            end_ap_server();  // resets ap_last_event_code to N
            if (uart_initialised) uart_flush_input(UART_NUM_0);
        }
        start_ap_server_flag = false;
        gpio_set_level(GPIO_ACTIVE_LED, 0);
        
        // listen for Serial (via BT in practice) to initiate a measurement protocol.
        // TODO convert this to use an event queue, and use this to interrupt exec of measurement_protocol() running as a separate task???? OR have evt queue task set flags used in this and scd4x_read_multiple()
        if (uart_initialised) {
            // Read data from the UART
            int len_rx = uart_read_bytes(UART_NUM_0, cmd, LOC_CODE_SIZE + 2, 500 / portTICK_PERIOD_MS);
            // squash any end-of-line chars
            while (len_rx > 0) {
                if (cmd[len_rx] == '\n') {
                    len_rx--;
                } else if (cmd[len_rx] == '\r') {
                    len_rx--;
                } else {
                    break;
                }
            }
            if (len_rx > 0) {
                cmd[len_rx] = 0;  // measurement_protocol() also applies forced truncation to the size of the destination logger record
                ESP_LOGD(TAG, "UART RX: %s", cmd);

                // special commands start with '/' + 's' to put device to sleep, 'c' for forced recalibration.
                if ((len_rx == 2) & (cmd[0] == '/')) {
                    if (cmd[1] == 's'){
                        ESP_LOGI(TAG, "Received 'sleep' command.");
                        app_logger_store();
                        vTaskDelay(2);
                        esp_deep_sleep_start();
                    } else if (cmd[1] == 'c') {
                        ESP_LOGI(TAG, "Received forced re-cal command.");
                        char buff[64];
                        snprintf(buff, sizeof(buff), "Forced re-calibration - takes at least %us.", cal_warmup_s);
                        uart_write_bytes(UART_NUM_0, buff, strlen(buff));
                        int32_t corr;
                        err = scd4x_perform_frc(&corr);
                        if (err == ESP_OK) {
                             snprintf(buff, sizeof(buff), "Correction = %lippm.", corr);
                            ESP_LOGI(TAG, "%s", buff);
                        } else {
                            snprintf(buff, sizeof(buff), "Forced re-calibration failed: %s.", esp_err_to_name(err));
                            ESP_LOGE(TAG, "%s", buff);
                        }
                        uart_write_bytes(UART_NUM_0, buff, strlen(buff));
                    }
                }
                
                measurement_protocol(cmd);
                uart_flush_input(UART_NUM_0);  // tail end of over-long input or input made during working should be binned.

                do_selfcheck = true;
            }
            
        } else {
            vTaskDelay(200 / portTICK_PERIOD_MS);
        }

    }

}