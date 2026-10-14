idf_component_register(SRCS "app_main.c"
                            "app_version.c"
                            "generic_task.c"
                            "http_stream.c"
                            "log_stream.c"
                            "ota_update.c"
                            "wifi_ap.c"
                    PRIV_REQUIRES gnss app_update esp_app_format esp_driver_gpio esp_driver_uart esp_http_server esp_hw_support esp_netif esp_system esp_wifi lwip mbedtls nvs_flash spi_flash
                    INCLUDE_DIRS ".")

# This diagnostic image changes the receiver choice and reboots itself.
# Keep it opt-in and build it in a separate directory, never for release.
option(GNSS_SERIAL_SELFTEST "Enable serial-only GNSS bench self-test" OFF)
if(GNSS_SERIAL_SELFTEST)
    target_sources(${COMPONENT_LIB} PRIVATE "${CMAKE_CURRENT_LIST_DIR}/../tools/test/gnss_serial_selftest.c")
    target_compile_definitions(${COMPONENT_LIB} PRIVATE GNSS_SERIAL_SELFTEST=1)
    set(GNSS_SERIAL_SELFTEST_ORIGINAL_CHOICE "" CACHE STRING "Recovery override for original choice: 0=off, 1=on, 2=default")
    if(NOT GNSS_SERIAL_SELFTEST_ORIGINAL_CHOICE STREQUAL "")
        if(NOT GNSS_SERIAL_SELFTEST_ORIGINAL_CHOICE MATCHES "^[012]$")
            message(FATAL_ERROR "GNSS_SERIAL_SELFTEST_ORIGINAL_CHOICE must be 0, 1 or 2")
        endif()
        target_compile_definitions(${COMPONENT_LIB} PRIVATE GNSS_SERIAL_SELFTEST_ORIGINAL_CHOICE=${GNSS_SERIAL_SELFTEST_ORIGINAL_CHOICE})
    endif()
endif()

set(STREAM_APP_VERSION_FLAVOR "main" CACHE STRING "Firmware identity suffix printed in boot/status logs")

execute_process(
    COMMAND git describe --tags --always --dirty
    WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
    OUTPUT_VARIABLE STREAM_APP_VERSION_GIT_TAG
    OUTPUT_STRIP_TRAILING_WHITESPACE
    ERROR_QUIET)

if(NOT STREAM_APP_VERSION_GIT_TAG)
    set(STREAM_APP_VERSION_GIT_TAG "unknown")
endif()

target_compile_definitions(${COMPONENT_LIB}
    PRIVATE
        APP_VERSION_GIT_TAG="${STREAM_APP_VERSION_GIT_TAG}"
        APP_VERSION_FLAVOR="${STREAM_APP_VERSION_FLAVOR}")
