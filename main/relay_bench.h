#pragma once

#include "esp_err.h"

/* THROWAWAY - section-relays Phase 1 bench gate. Starts the counter-byte sender on UART_NUM_2. */
esp_err_t relay_bench_start(void);
