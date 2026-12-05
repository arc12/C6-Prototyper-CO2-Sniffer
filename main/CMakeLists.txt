# so that the build date reported on the web pages is updated with a partial build (otherwise it reports build date of core-components).
file (TOUCH_NOCREATE "../core-components/ap_server/include/version.h")

idf_component_register(SRCS "main.c"
                    REQUIRES esp_driver_uart app_logger c6_prototyper_core scd4x
                    INCLUDE_DIRS ".")