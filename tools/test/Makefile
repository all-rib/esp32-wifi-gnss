# Host-side unit tests for the GNSS/UBX code in components/gnss/ (plain C, no ESP-IDF).
#   make -C tools/test
CC ?= cc
CFLAGS ?= -std=c11 -Wall -Wextra -Werror -O1 -g -fsanitize=address,undefined
GNSS := ../../components/gnss
SRC := gnss_m10_host_test.c $(GNSS)/ubx.c $(GNSS)/gnss_m10.c $(GNSS)/gnss_config_text.c

test: gnss_m10_host_test stream_pacing_host_test nmea_fused_host_test reset_policy_host_test blackbox_host_test mpu_variant_host_test flash_count_host_test fusion_settings_host_test fusion_http_host_test fusion_http_stock_host_test keep_host_test
	./gnss_m10_host_test
	./stream_pacing_host_test
	./nmea_fused_host_test
	./reset_policy_host_test
	./blackbox_host_test
	./mpu_variant_host_test
	./flash_count_host_test
	./fusion_settings_host_test
	./fusion_http_host_test
	./fusion_http_stock_host_test
	./keep_host_test
	CC="$(CC)" CFLAGS="$(CFLAGS)" python3 gnss_pipeline_host_test.py

gnss_m10_host_test: $(SRC) $(GNSS)/include/ubx.h $(GNSS)/include/gnss_m10.h $(GNSS)/include/gnss_config_text.h
	$(CC) $(CFLAGS) -I$(GNSS)/include -o $@ $(SRC)

stream_pacing_host_test: stream_pacing_host_test.c ../../main/stream_pacing.h
	$(CC) $(CFLAGS) -I../../main -o $@ stream_pacing_host_test.c

FUSION := ../../components/gnss_fusion
CORE := ../../components/fusion
CORE_SRC := $(wildcard $(CORE)/src/*.c $(CORE)/src/sensors/*.c)
fusion_settings_host_test: fusion_settings_host_test.c $(FUSION)/fusion_settings.c $(FUSION)/fusion_tuning.c $(CORE_SRC) $(FUSION)/include/fusion_params.def
	$(CC) $(CFLAGS) -I$(FUSION)/include -I$(CORE)/include -I../../components/supervisor/include -o $@ fusion_settings_host_test.c $(FUSION)/fusion_settings.c $(FUSION)/fusion_tuning.c $(CORE_SRC) ../../components/supervisor/rtc_seal.c -lm

KEEP := ../../components/keep
HTTP_TEST_SRC := fusion_http_host_test.c ../../main/fusion_http.c $(FUSION)/fusion_settings.c
HTTP_TEST_INC := -Ihttp_stubs -I../../main -I$(FUSION)/include -I../../components/supervisor/include -I$(KEEP)/include
fusion_http_host_test: $(HTTP_TEST_SRC) $(FUSION)/include/fusion_params.def
	$(CC) $(CFLAGS) $(HTTP_TEST_INC) -o $@ $(HTTP_TEST_SRC) -lm

fusion_http_stock_host_test: $(HTTP_TEST_SRC) $(FUSION)/include/fusion_params.def
	$(CC) $(CFLAGS) -DCONFIG_GNSS_FUSION=0 $(HTTP_TEST_INC) -o $@ $(HTTP_TEST_SRC) -lm
nmea_fused_host_test: nmea_fused_host_test.c $(FUSION)/nmea_fused.c $(FUSION)/private/nmea_fused.h
	$(CC) $(CFLAGS) -I$(FUSION)/private -o $@ nmea_fused_host_test.c $(FUSION)/nmea_fused.c -lm

SUPERVISOR := ../../components/supervisor
reset_policy_host_test: reset_policy_host_test.c $(SUPERVISOR)/reset_policy.c $(SUPERVISOR)/include/reset_policy.h $(SUPERVISOR)/rtc_seal.c $(SUPERVISOR)/include/rtc_seal.h
	$(CC) $(CFLAGS) -I$(SUPERVISOR)/include -o $@ reset_policy_host_test.c $(SUPERVISOR)/reset_policy.c $(SUPERVISOR)/rtc_seal.c

blackbox_host_test: blackbox_host_test.c $(SUPERVISOR)/bb_core.c $(SUPERVISOR)/include/bb_core.h $(SUPERVISOR)/include/bb_events.h $(SUPERVISOR)/rtc_seal.c
	$(CC) $(CFLAGS) -I$(SUPERVISOR)/include -o $@ blackbox_host_test.c $(SUPERVISOR)/bb_core.c $(SUPERVISOR)/rtc_seal.c

KEEP_TEST_SRC := keep_host_test.c $(KEEP)/keep_core.c $(SUPERVISOR)/bb_core.c $(SUPERVISOR)/rtc_seal.c $(FUSION)/mount_payload.c
keep_host_test: $(KEEP_TEST_SRC) $(KEEP)/include/keep_core.h $(SUPERVISOR)/include/bb_core.h $(SUPERVISOR)/include/bb_events.h $(FUSION)/include/mount_payload.h
	$(CC) $(CFLAGS) -I$(KEEP)/include -I$(SUPERVISOR)/include -I$(FUSION)/include -o $@ $(KEEP_TEST_SRC) -lm

flash_count_host_test: flash_count_host_test.c $(SUPERVISOR)/include/flash_count_core.h
	$(CC) $(CFLAGS) -I$(SUPERVISOR)/include -o $@ flash_count_host_test.c

MPU := ../../components/mpu6050
mpu_variant_host_test: mpu_variant_host_test.c $(MPU)/mpu6050.c $(MPU)/include/mpu6050.h
	$(CC) $(CFLAGS) -Istubs -I$(MPU)/include -o $@ mpu_variant_host_test.c $(MPU)/mpu6050.c

clean:
	rm -f gnss_m10_host_test stream_pacing_host_test nmea_fused_host_test reset_policy_host_test blackbox_host_test mpu_variant_host_test flash_count_host_test
	rm -f fusion_settings_host_test fusion_http_host_test fusion_http_stock_host_test keep_host_test

.PHONY: test clean
