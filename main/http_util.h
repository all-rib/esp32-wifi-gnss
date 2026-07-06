#pragma once

#include <errno.h>
#include <stdbool.h>

#include "esp_http_server.h"
#include "lwip/sockets.h"

static inline bool http_client_is_connected(httpd_req_t *req)
{
	const int fd = httpd_req_to_sockfd(req);
	char byte;
	const int received = recv(fd, &byte, sizeof(byte), MSG_PEEK | MSG_DONTWAIT);

	if (received == 0) {
		return false;
	}

	if (received < 0 && errno != EAGAIN && errno != EWOULDBLOCK) {
		return false;
	}

	return true;
}
