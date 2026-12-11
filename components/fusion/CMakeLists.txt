# Sources copied from the filter's home repo by its tools/sync_core.sh: edit them there, not here.
if(CONFIG_GNSS_FUSION)
    set(srcs "src/kf.c" "src/car_model.c" "src/fusion.c" "src/health.c" "src/mount_est.c"
             "src/sensors/gnss_pvt.c" "src/sensors/imu.c" "src/sensors/still.c")
else()
    set(srcs "")
endif()
idf_component_register(SRCS ${srcs} INCLUDE_DIRS "include")
