idf_component_register(SRCS "bb_core.c"
                            "blackbox.c"
                            "reset_policy.c"
                            "reset_ctl.c"
                            "supervisor.c"
                            "test_hooks.c"
                    INCLUDE_DIRS "include"
                    REQUIRES esp_http_server
                    PRIV_REQUIRES esp_app_format esp_event esp_timer esp_wifi nvs_flash)

# blackbox.c records a crash (cause, PC, backtrace, task) in RTC memory, then hands over to
# ESP-IDF's own panic handler: every call to esp_panic_handler goes to __wrap_esp_panic_handler.
target_link_libraries(${COMPONENT_LIB} INTERFACE "-Wl,--wrap=esp_panic_handler"
                                                 "-Wl,-u,__wrap_esp_panic_handler")
