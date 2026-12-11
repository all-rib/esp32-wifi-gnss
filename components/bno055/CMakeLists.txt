# Driver source copied by the filter repo's tools/sync_core.sh; only the chosen IMU is built.
if(CONFIG_GNSS_FUSION_IMU_BNO055)
    set(srcs "bno055.c")
else()
    set(srcs "")
endif()
idf_component_register(SRCS ${srcs} INCLUDE_DIRS "include" REQUIRES esp_driver_i2c esp_timer)
