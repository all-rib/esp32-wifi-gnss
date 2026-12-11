if(CONFIG_GNSS_FUSION)
    set(srcs "gnss_fusion.c" "nmea_fused.c")
else()
    set(srcs "")
endif()
idf_component_register(SRCS ${srcs}
                    INCLUDE_DIRS "include"
                    PRIV_INCLUDE_DIRS "private"
                    PRIV_REQUIRES fusion bno055 mpu6050 esp_driver_i2c esp_timer nvs_flash supervisor)
