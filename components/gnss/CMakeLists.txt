idf_component_register(SRCS "gnss.c"
                            "gnss_config_text.c"
                            "gnss_m10.c"
                            "ubx.c"
                    INCLUDE_DIRS "include"
                    PRIV_REQUIRES esp_driver_gpio esp_driver_uart esp_timer nvs_flash gnss_fusion supervisor)
