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

// Bluetooth control!
// Although it would have been possible to use the ESP32 radio, this was not done because: a) I like to be able to use wired UART for dev/test; b) effort!
// What kind of BT/Serial interface?
// HM-11 with firmware v709+ is the preferred (and default) adapter, with its auto-sleep feature configured (AT+PWRM0) otherwise the module will consume ~8.5mA even when ESP32 asleep.
// Auto-sleep still allows connection and the device will sleep on disconnect.
// Sleep curent depends on the advertising interval. Default ADVI0 = 100ms interval => 0.5mA. Use AT+ADVI5 = 600ms interval => 120uA. The price is connection delay.
// Additional HM-11 setup: AT+TYPE3 (means PIN requred but phone Serial Bluetooth Terminal will be able to connect OK); AT+NOTI0 (prevents OK+CONN and OK+LOST being sent to ESP32, which will be seen as user locations)
#define CONFIG_BT_HM11
// BT05 (at least the clone I have) has the bad behaviour of emitting ERROR even when not an AT message and the clones I have do not support PWRM so these are "always on".
// #define CONFIG_BT_BT05

// UART Commands are simply short location codes (or 2 char instructions), well within the allocated buffer. Must be at least 2 bytes longer than LOC_CODE_SIZE
#define CMD_BUFF_SIZE 16
char cmd[CMD_BUFF_SIZE];
bool cmd_pending = false;

extern bool start_ap_server_flag;  // in core
extern uint16_t cal_warmup_s;  // in scd4x
extern int8_t scd4x_mode;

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

// For local use, accepting the record in structured form is more convenient. Does not support return of heading as format_record()
size_t format_record_structured(data_unit_t structured_record, char* formatted, size_t buff_size, bool as_csv){
    size_t str_len;

    // take account of possible missing values - signalled by -MAX_FLT - (and apply dp formatting)
    char s_co2_min[8];
    char s_co2_mean[10];
    char s_co2_max[8];
    char s_co2_rd_pc[8];
    char s_temp[8];
    const char* missing_val = (as_csv)?"":"?";  // "" for missing data if CSV else "?"
    int16_to_string_guarded(s_co2_min, 8, structured_record.co2_min, "%u", missing_val);
    float_to_string_guarded(s_co2_mean, 8, structured_record.co2_mean, "%.1f", missing_val);
    int16_to_string_guarded(s_co2_max, 8, structured_record.co2_max, "%u", missing_val);
    float_to_string_guarded(s_co2_rd_pc, 8, structured_record.co2_rd_pc, "%.2f", missing_val);
    float_to_string_guarded(s_temp, 8, structured_record.temp, "%.3f", missing_val);
    
    if (as_csv){
        str_len = snprintf(formatted, buff_size, "%lu,%u,%s,%s,%s,%s,%s,%s\n", structured_record.timestamp, structured_record.ix,
                s_co2_min, s_co2_mean, s_co2_max, s_co2_rd_pc, s_temp, structured_record.loc_code);
    } else {
        // Version for user-facing format of one record from datalog
        str_len = snprintf(formatted, buff_size, "@%s: Timestamp=%lu, ix=%u, CO2/ppm: min=%s, mean=%s, max=%s, CO2 RD=%s%%, T=%sC\n",
            structured_record.loc_code, structured_record.timestamp, structured_record.ix, s_co2_min, s_co2_mean, s_co2_max, s_co2_rd_pc, s_temp);
    }

    return str_len;
}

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
        str_len = format_record_structured(record.struct_rep, formatted, buff_size, as_csv);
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

// may be used in main or as a callback when long-running things are happening.
// checks for a pending abort command and returns true if so. Also sends a '.' character to UART0 if with_progress is true and no abort.
// Also detects WS button interrupt via start_ap_server_flag
bool check_abort(bool with_progress){
    bool abort = false;
    if (cmd_pending) {
        if ((cmd[0] == '.') & (cmd[1] == 'a')){
            abort = true;
            cmd_pending = false;
        }
    }
    if (start_ap_server_flag) {
        abort = true;
    }
    if (abort) {
        uart_write_bytes(UART_NUM_0, "abort!\n", 7);
    } else if (with_progress) {
        uart_write_bytes(UART_NUM_0, ".", 1);
    }

    return abort;
}

esp_err_t fan_inducation(bool with_progress) {
    esp_err_t err = ESP_OK;
    gpio_set_level(CONFIG_FAN_GPIO, 1);
    for (uint16_t i=0; i<fan_dur_s; i++){
        if (check_abort(with_progress)) {
            ESP_LOGI(TAG, "Abort request handled during induction period.");
            err = ESP_ERR_NOT_FINISHED;
            break;
        }
        vTaskDelay(1000 / portTICK_PERIOD_MS);
    }
    gpio_set_level(CONFIG_FAN_GPIO, 0);
    return err;
}

esp_err_t measurement_protocol(char *loc_code){
    loc_code[LOC_CODE_SIZE - 1] = 0;  // forced truncation if required

    uart_write_bytes(UART_NUM_0, loc_code, strlen(loc_code));

    char buff[128];

    if (scd4x_mode <= 0) {
        snprintf(buff, sizeof(buff), "Sensor missing or stopped.");
        uart_write_bytes(UART_NUM_0, buff, strlen(buff));
    }

    // Fan and wait
    snprintf(buff, sizeof(buff), ":\n> fan (%us)", fan_dur_s);
    uart_write_bytes(UART_NUM_0, buff, strlen(buff));
    esp_err_t err = fan_inducation(true);
    if (err != ESP_OK) return err;
    snprintf(buff, sizeof(buff), "|\n> wait (%us)", wait_dur_s);  // mark end of fan and start of wait
    uart_write_bytes(UART_NUM_0, buff, strlen(buff));
    for (uint16_t i=0; i<wait_dur_s; i++){
        if (check_abort(true)) {
            ESP_LOGI(TAG, "Abort request handled during measurement_protocol() wait period.");
            return ESP_ERR_NOT_FINISHED;
        }
        vTaskDelay(1000 / portTICK_PERIOD_MS);
    }
    uart_write_bytes(UART_NUM_0, "|\n", 2);  // mark end of wait

    time_t now;
    data_unit_t record;
    strncpy(record.loc_code, loc_code, LOC_CODE_SIZE);

    uint8_t ix = 1;

    while (ix <= max_tries){
        // announce a try
        uart_write_bytes(UART_NUM_0, "> sampling", 10);

        time(&now);
        record.timestamp = (uint32_t) now;
        record.ix = ix;
        ESP_LOGD(TAG, "Measurement iteration #%u", ix);
        esp_err_t err = scd4x_read_multiple(n_samples, &record.co2_min, &record.co2_mean, &record.co2_max, &record.co2_rd_pc, &record.temp);
        if (err == ESP_OK){
            uart_write_bytes(UART_NUM_0, "|\n", 2);
            err = write_record(&record);
            // format_record copies the bytes into another struct before formatting (fine for extract from Flash) but inelegant for current case
            // size_t index = format_record((uint8_t *)(&record), buff, sizeof(buff), false);
            size_t index = format_record_structured(record, buff, sizeof(buff), false);
            uart_write_bytes(UART_NUM_0, buff, index);
        } else if (err == ESP_ERR_NOT_FINISHED) {  // user-requested abort in read-multiple
            ESP_LOGI(TAG, "Abort request handled during measurement_protocol() measurements.");
            return err;
        } else {
            // write  error msg to UART and exit measurement_protocol()
            snprintf(buff, sizeof(buff), "%s\n", esp_err_to_name(err));
            uart_write_bytes(UART_NUM_0, buff, strlen(buff));
            return err;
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

    return ESP_OK;  // even if did not converge

}

// UART events are picked up from a queue, driven by UART interrupts.
// Commands are stored in the cmd buffer and cmd_pending set; this is picked up and used in the main loop or in callbacks set on long-running measurement or FRC
static void uart_event_task(void *pvParameters)
{
    uart_event_t event;
    for (;;) {
        //Waiting for UART event.
        if (xQueueReceive(uart0_queue, (void *)&event, (TickType_t)portMAX_DELAY)) {
            bzero(cmd, CMD_BUFF_SIZE);
            ESP_LOGD(TAG, "uart event type: %d, size:%d", event.type, event.size);
            if (event.type == UART_DATA) {  // Event of UART receiving data
                int len_rx = uart_read_bytes(UART_NUM_0, cmd, MIN(event.size, CMD_BUFF_SIZE-1), portMAX_DELAY);  // tolerate over-long input
                // squash any end-of-line chars
                while (len_rx > 0) {
                    if (cmd[len_rx - 1] == '\n') {
                        cmd[len_rx - 1] = 0;
                        len_rx--;
                    } else if (cmd[len_rx - 1] == '\r') {
                        cmd[len_rx - 1] = 0;
                        len_rx--;
                    } else {
                        break;
                    }
                }
                #ifdef CONFIG_BT_BT05
                // If the BT05 BLE/Serial module is being used and is disconnected during a measuring operation, the text which is sent to the UART to show progress/results
                // causes the module to respond ERROR. Trigger an abort if there is work going on (cmd_pending remains true until measurement has exited) else suppress.
                if (strcmp(cmd, "ERROR") == 0) {
                    if (cmd_pending) {
                        strcpy(cmd, ".a");
                        len_rx = 2;
                        ESP_LOGI(TAG, "BT disconnect inferred - inject abort command.");
                    } else {
                        len_rx = 0;
                    }
                }
                #endif
                #ifdef CONFIG_BT_HM11
                // response to AT+SLEEP should be suppressed as it is not a user command
                if (strcmp(cmd, "OK+SLEEP") == 0) len_rx = 0;
                #endif
                cmd_pending = (len_rx > 0);
                if (cmd_pending) ESP_LOGD(TAG, "[UART DATA]: %s", cmd);
            }
            if (event.size >= CMD_BUFF_SIZE) uart_flush_input(UART_NUM_0);  // loose any over-size input
        }
    }
    vTaskDelete(NULL);  // ?????? was in espressif example, but we never get here !!
}

void go_to_sleep(){
    #ifndef CONFIG_BT_HM11
    // do not sent msg to UART as it may wake an already-sleeping HM-11
    uart_write_bytes(UART_NUM_0, "->sleep\n", 8);
    #endif
    scd4x_standby();
    end_ap_server();  // AP tear-down required to keep sleep current low
    app_logger_store();
    vTaskDelay(2);  // allow any log messages to propagate to ringbuf
    esp_deep_sleep_start();
}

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

    // early signal that the device has started. this is intended to provide feedback to a button push. otherwise there is quite some delay until the AP/WS check below
    gpio_set_level(GPIO_ACTIVE_LED, 1);

    // gpio_set_direction(CONFIG_FAN_GPIO, GPIO_MODE_OUTPUT);  // doesn't work
    gpio_config_t io_conf = {
        .intr_type = GPIO_INTR_DISABLE,
        .mode = GPIO_MODE_OUTPUT,
        .pin_bit_mask = (1ULL << CONFIG_FAN_GPIO),
        .pull_down_en = 0,
        .pull_up_en = 0};
    gpio_config(&io_conf);
    gpio_set_level(CONFIG_FAN_GPIO, 0);
    
    // #if CONFIG_MAIN_LOG_LEVEL == 4
    // gpio_dump_io_configuration(stdout, (1ULL << 15) | (1ULL << CONFIG_FAN_GPIO));
    // #endif

    main_load_settings();

    init_data_logger(data_unit_size, data_slot_size);

    // Configurable settings (via web server). Ordering here -> UI order.
    app_settings_sources[0] = core_ass;
    app_settings_sources[1] = main_ass;
    app_settings_sources[2] = scd4x_ass;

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
    esp_err_t err = uart_driver_install(UART_NUM_0, 130, 0, 5, &uart0_queue, 0);  // RX ring buffer must be larger than HW (which is 128 for HP Core UARTs)
    if (err == ESP_OK) err = uart_param_config(UART_NUM_0, &uart_config);
    uart_initialised = (err == ESP_OK);
    if (uart_initialised){
        #ifdef CONFIG_BT_HM11
        // the POR or wake sequence will send chaacters to UART which will wake the HM-11, but we want it to remain asleep until connected-to.
        // If a POR occurs while connected then we just get AT+SLEEP sent over BLE, but HM-11 will sleep once we disconnect so all good!
        // if (esp_sleep_get_wakeup_cause() == ESP_SLEEP_WAKEUP_UNDEFINED)
        // observed that on POR the HM-11 did not appear to end up asleep. Just pre-pending \n to AT+SLEEP did not work. Problem not seen with interrupt wake but lets do always
        uart_write_bytes(UART_NUM_0, "\n", 1);
        vTaskDelay(50 / portTICK_PERIOD_MS);
        strcpy(cmd, "AT+SLEEP");
        #else
        strcpy(cmd, "Ready!\n");  // direct UART connection
        #endif
        uart_write_bytes(UART_NUM_0, cmd, strlen(cmd));
        //Create a task to handler UART event from ISR
        xTaskCreate(uart_event_task, "uart_event_task", 3072, NULL, 12, NULL);
    } else {
        ESP_LOGE(TAG, "Uart init %s", esp_err_to_name(err));
        app_logger_store();
    }

    // This has substantial delay built-in so makes the WS start slow on POR, which is annoying... but it must be done before WS otherwise "live" readings fail.
    scd4x_init_continuous(false);  // high performance mode
    scd4x_set_abort_callback(check_abort);

    // first param is usually the do-work callback, but this is all done below. Others are needed by WS-driven UI.
    core_set_data_callbacks(NULL, format_record, time_of_record, live_reading);
    
    // This is essentially what appears in core_ao_activity() but "broken into" to allow for the sampling protocol
    // ie the operating loop is all here.
    // Check to start up the SoftAP and web-server if the time is not set (to allow it to be set and block work until it is).
    time_t now;
    time(&now);
    start_ap_server_flag |= (now < 1750594779);
    bool do_selfcheck = true;

    uint32_t loop_cnt = 0;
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
                go_to_sleep();
            }
            app_logger_store();
            do_selfcheck = false;

            write_syslog_float_float(now, SYSLOG_RTYPE_SELFCHECK, v_in, 0.0);
        }
        #endif

        // AP start if GPIO interrupt recorded and wait until webserver exit/inactivity before resuming normal looping
        if (start_ap_server_flag) {
            begin_ap_server();
            gpio_set_level(GPIO_ACTIVE_LED, 1);
            ESP_LOGI(TAG, "Checking for SoftAP/WS inactivity.");
            while (true){
                time(&now);
                bool timeout = (now - ap_last_event_time) > CONFIG_CORE_AP_ACTIVITY_TIMEOUT_SECONDS;
                if (timeout || (ap_last_event_code == 'D') || (ap_last_event_code == 'Q') || (ap_last_event_code == 'S')){
                    char reason = (timeout)?'T':ap_last_event_code;
                    ESP_LOGI(TAG, "Webserver inactivity/quit (%c).", reason);
                    if (ap_last_event_code == 'S') {
                        ESP_LOGI(TAG, "User action => entering sleep without timer wakeup.");
                        go_to_sleep();
                    }
                    break;
                }
                app_logger_store();
                vTaskDelay(200 / portTICK_PERIOD_MS);
            }
            end_ap_server();  // resets ap_last_event_code to N
            if (uart_initialised) uart_flush_input(UART_NUM_0);
            if (cmd_pending) {
                ESP_LOGI(TAG, "Cleared pending command sent during AP/WS activity.");
                cmd_pending = false;  // loose commands send during AP/WS mode
            }
        }
        start_ap_server_flag = false;
        gpio_set_level(GPIO_ACTIVE_LED, 0);
        
        // check the stashed command from the event queue UART listener
        if (cmd_pending){
            ESP_LOGD(TAG, "Process cmd: %s", cmd);
            // special commands start with '.' + 's' to put device to sleep, 'c' for forced recalibration, 'w' to start the AP/web.
            // There is also .a for abort of some actions, but this is handled elsewhere (callback).
            if (cmd[0] == '.') {
                char buff[64];
                if (cmd[1] == 's'){
                    ESP_LOGI(TAG, "Received 'sleep' command.");
                    uart_write_bytes(UART_NUM_0, "->sleep\n", 8);
                    go_to_sleep();
                } else if (cmd[1] == 'c') {
                    ESP_LOGI(TAG, "Received forced re-cal command.");
                    snprintf(buff, sizeof(buff), "Forced re-calibration - takes at least %us.", cal_warmup_s + fan_dur_s);
                    uart_write_bytes(UART_NUM_0, buff, strlen(buff));
                    if (fan_inducation(true) == ESP_OK) {
                        int32_t corr;
                        err = scd4x_perform_frc(&corr);
                        if (err == ESP_OK) {
                            snprintf(buff, sizeof(buff), "\nCorrection = %lippm.\n", corr);
                            ESP_LOGI(TAG, "%s", buff);
                            time(&now);
                            write_syslog_i32(now, SYSLOG_RTYPE_APP_A, corr);
                        } else {
                            snprintf(buff, sizeof(buff), "\nForced re-calibration failed: %s.\n", esp_err_to_name(err));
                            ESP_LOGE(TAG, "%s", buff);
                        }
                        uart_write_bytes(UART_NUM_0, buff, strlen(buff));
                    }
                } else if (cmd[1] == 'w') {
                    start_ap_server_flag = true;
                    snprintf(buff, sizeof(buff), "Started WiFi AP.\n");
                    uart_write_bytes(UART_NUM_0, buff, strlen(buff));
                } else if (cmd[1] == 'a') {
                    // ignore abort commands when there is nothing to abort
                } else {
                    snprintf(buff, sizeof(buff), "Unknown command '%c'.\n", cmd[1]);
                    uart_write_bytes(UART_NUM_0, buff, strlen(buff));

                }
            } else {
                measurement_protocol(cmd);
            }
            
            app_logger_store();
            
            do_selfcheck = true;
            cmd_pending = false;
        }

        // make activity led flash to indicate loop running. One 100ms flash every ~5s during inactivity
        if (loop_cnt % 25 == 0) {
            gpio_set_level(GPIO_ACTIVE_LED, 1);
            vTaskDelay(100 / portTICK_PERIOD_MS);
            gpio_set_level(GPIO_ACTIVE_LED, 0);
        } else {
            vTaskDelay(200 / portTICK_PERIOD_MS);
        }

        loop_cnt++;

    }

}