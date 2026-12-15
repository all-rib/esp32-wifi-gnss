idf_component_register(SRCS "bb_core.c"
                            "blackbox.c"
                            "flash_count.c"
                            "reset_policy.c"
                            "reset_ctl.c"
                            "rtc_seal.c"
                            "supervisor.c"
                            "test_hooks.c"
                    INCLUDE_DIRS "include"
                    REQUIRES esp_http_server
                    PRIV_REQUIRES bootloader_support esp_app_format esp_event esp_hw_support esp_partition esp_timer esp_wifi spi_flash)

# blackbox.c notes in RTC memory whether a crash was an abort() (event 25) or not (event 2), then
# hands over to ESP-IDF's own panic handler: every call to esp_panic_handler goes to
# __wrap_esp_panic_handler.
# flash_count.c counts every flash write and erase the same way (flash_count.h).
target_link_libraries(${COMPONENT_LIB} INTERFACE "-Wl,--wrap=esp_panic_handler"
                                                 "-Wl,-u,__wrap_esp_panic_handler"
                                                 "-Wl,--wrap=esp_flash_write"
                                                 "-Wl,-u,__wrap_esp_flash_write"
                                                 "-Wl,--wrap=esp_flash_write_encrypted"
                                                 "-Wl,-u,__wrap_esp_flash_write_encrypted"
                                                 "-Wl,--wrap=esp_flash_erase_region"
                                                 "-Wl,-u,__wrap_esp_flash_erase_region")
