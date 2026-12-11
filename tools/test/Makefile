# Host-side unit tests for the GNSS/UBX code in components/gnss/ (plain C, no ESP-IDF).
#   make -C tools/test
CC ?= cc
CFLAGS ?= -std=c11 -Wall -Wextra -Werror -O1 -g -fsanitize=address,undefined
GNSS := ../../components/gnss
SRC := gnss_m10_host_test.c $(GNSS)/ubx.c $(GNSS)/gnss_m10.c $(GNSS)/gnss_config_text.c

test: gnss_m10_host_test stream_pacing_host_test relay_proto_host_test
	./gnss_m10_host_test
	./stream_pacing_host_test
	./relay_proto_host_test
	CC="$(CC)" CFLAGS="$(CFLAGS)" python3 gnss_pipeline_host_test.py

gnss_m10_host_test: $(SRC) $(GNSS)/include/ubx.h $(GNSS)/include/gnss_m10.h $(GNSS)/include/gnss_config_text.h
	$(CC) $(CFLAGS) -I$(GNSS)/include -o $@ $(SRC)

stream_pacing_host_test: stream_pacing_host_test.c ../../main/stream_pacing.h
	$(CC) $(CFLAGS) -I../../main -o $@ stream_pacing_host_test.c

relay_proto_host_test: relay_proto_host_test.c ../../main/relay_proto.h
	$(CC) $(CFLAGS) -I../../main -o $@ relay_proto_host_test.c

clean:
	rm -f gnss_m10_host_test stream_pacing_host_test relay_proto_host_test

.PHONY: test clean
