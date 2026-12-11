#pragma once
#include "esp_http_server.h"
/* Three handlers in both stock and fusion builds; stock reports fusion=off. */
esp_err_t fusion_http_register(httpd_handle_t server);
