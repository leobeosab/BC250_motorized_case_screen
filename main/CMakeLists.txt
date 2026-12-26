idf_component_register(SRCS "bc250screen.c"
                    INCLUDE_DIRS "."
                    PRIV_REQUIRES esp_driver_gpio
                                  esp_timer)
