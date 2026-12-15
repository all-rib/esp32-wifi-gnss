idf_component_register(SRCS "keep_core.c"
                            "keep.c"
                    INCLUDE_DIRS "include"
                    REQUIRES esp_http_server supervisor
                    PRIV_REQUIRES esp_hw_support)
