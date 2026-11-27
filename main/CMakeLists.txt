idf_component_register(SRCS "main.c"
                    REQUIRES esp_driver_uart app_logger c6_prototyper_core scd4x
                    INCLUDE_DIRS ".")