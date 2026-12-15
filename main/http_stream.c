/*
 * Bounded asynchronous HTTP read fan-out and GNSS mock-input upload.
 *
 * Reduced from ESP-IDF's protocols/http_server/async_handlers example.
 * Fixed workers keep long-running read responses and write uploads out of the
 * HTTP daemon so one connected client cannot stop it from accepting another.
 *
 * The HTTP dispatcher is the only consumer of the GNSS publication queue. It
 * copies each publication to a snapshot and wakes every stream worker. Giving
 * each client the publication queue directly would be incorrect: one client
 * would remove bytes before another client could see them.
 *
 * A stream worker sends a snapshot only after the tablet has acknowledged the
 * previous one (see stream_pacing.h), so a weak link never accumulates stale
 * positions in the TCP send buffer.
 */

#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>

#include "esp_check.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "lwip/api.h"
#include "lwip/priv/sockets_priv.h"
#include "lwip/priv/tcpip_priv.h"
#include "lwip/tcp.h"

#include "app_version.h"
#include "blackbox.h"
#include "power_save.h"
#include "test_hooks.h"
#include "generic_task.h"
#include "gnss.h"
#include "http_stream.h"
#include "http_util.h"
#include "fusion_http.h"
#include "keep.h"
#include "log_stream.h"
#include "ota_update.h"
#include "stream_pacing.h"

#define HTTP_REQUEST_QUEUE_LENGTH CONFIG_STREAM_MAX_HTTP_CLIENTS
#define HTTP_WRITE_REQUEST_QUEUE_LENGTH 1
#define HTTP_STACK_TASK_STACK_SIZE 3072
#define HTTP_WORKER_TASK_STACK_SIZE 4096
#define HTTP_WRITE_WORKER_TASK_STACK_SIZE 4096
#define HTTP_STACK_TASK_PRIORITY (tskIDLE_PRIORITY + 4)
#define HTTP_WORKER_TASK_PRIORITY (tskIDLE_PRIORITY + 4)
#define HTTP_WRITE_WORKER_TASK_PRIORITY (tskIDLE_PRIORITY + 4)
#define HTTP_DISCONNECT_CHECK_MS 1000
/* How often a worker rechecks a socket whose last publication is not acknowledged yet. */
#define HTTP_STREAM_PACING_POLL_MS 20
/* Same as the tablet's own silence timeout: past this, the link is not worth keeping. */
#define HTTP_STREAM_STALL_CLOSE_MS 4000
/*
 * A new client is not sent a pair older than this. While the module sleeps (power REST) the
 * last pair stays in memory; a client that reconnected after its silence timeout got that
 * old fix as if it were current (2026-12-09 recording: one 15-minute-old pair every 31 s).
 */
#define HTTP_STREAM_STALE_MS 2000
#define HTTP_WRITE_BUFFER_SIZE 512

typedef struct {
	httpd_req_t *req;
	const char *content_type;
} http_async_request_t;

static const char *TAG = "http_stream";
static QueueHandle_t s_http_request_queue;
static QueueHandle_t s_http_write_request_queue;
static SemaphoreHandle_t s_http_worker_ready;
static SemaphoreHandle_t s_http_write_worker_ready;
static SemaphoreHandle_t s_latest_mutex;
static TaskHandle_t s_worker_handles[CONFIG_STREAM_MAX_HTTP_CLIENTS];
static uint8_t s_worker_indexes[CONFIG_STREAM_MAX_HTTP_CLIENTS];
static gnss_publication_t s_latest_publication;
static bool s_has_latest_publication;
static TickType_t s_latest_tick; /* when s_latest_publication was stored */

static bool latest_publication_copy_if_new(gnss_publication_t *publication,
					   uint32_t last_sequence)
{
	bool copied = false;

	xSemaphoreTake(s_latest_mutex, portMAX_DELAY);
	if (s_has_latest_publication && s_latest_publication.sequence != last_sequence) {
		*publication = s_latest_publication;
		copied = true;
	}
	xSemaphoreGive(s_latest_mutex);

	return copied;
}

typedef struct {
	struct tcpip_api_call_data call;
	int fd;
	bool known;
	size_t unacked;
} stream_unacked_query_t;

/*
 * Runs in the TCP/IP thread, which owns every TCP control block. The stream
 * worker holds the async request for the whole response, so the HTTP server
 * cannot close this socket while it is read here.
 */
static err_t stream_unacked_read(struct tcpip_api_call_data *call)
{
	stream_unacked_query_t *query = (stream_unacked_query_t *)call;
	struct lwip_sock *sock = lwip_socket_dbg_get_socket(query->fd);

	query->known = false;
	if (sock != NULL && sock->conn != NULL &&
	    NETCONNTYPE_GROUP(netconn_type(sock->conn)) == NETCONN_TCP &&
	    sock->conn->pcb.tcp != NULL) {
		query->unacked = TCP_SND_BUF - tcp_sndbuf(sock->conn->pcb.tcp);
		query->known = true;
	}

	return ERR_OK;
}

/*
 * Bytes written to this socket that the tablet has not acknowledged yet
 * (unsent plus in flight). lwIP has no socket option for it. Returns 0 when
 * the socket is no longer a TCP connection: the next send then fails and ends
 * the stream the usual way.
 */
static size_t stream_unacked_bytes(int fd)
{
	stream_unacked_query_t query = { .fd = fd };

	if (tcpip_api_call(stream_unacked_read, &query.call) != ERR_OK || !query.known) {
		return 0;
	}

	return query.unacked;
}

static esp_err_t stream_response_send(httpd_req_t *req, uint8_t worker_index, const char *content_type)
{
	uint32_t last_sequence = 0;
	stream_pacing_t pacing = { 0 };
	const int fd = httpd_req_to_sockfd(req);

	ESP_LOGI(TAG, "stream client connected on worker %u", worker_index);

	/*
	 * A chunk is written in three pieces (size line, data, CRLF). With Nagle
	 * on, the data would wait for the tablet to acknowledge the size line,
	 * which can take its whole delayed-ACK time.
	 */
	const int nodelay = 1;
	if (setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &nodelay, sizeof(nodelay)) != 0) {
		ESP_LOGW(TAG, "stream worker %u: TCP_NODELAY failed: errno %d", worker_index, errno);
	}

	httpd_resp_set_type(req, content_type);
	httpd_resp_set_hdr(req, "Cache-Control", "no-store");

	/*
	 * Notifications can accumulate while a worker is idle. Clear that wakeup;
	 * the snapshot below remains the source of truth for the newest bytes.
	 */
	ulTaskNotifyTake(pdTRUE, 0);

	/* Skip a stale snapshot: the client waits for the next real pair instead. */
	xSemaphoreTake(s_latest_mutex, portMAX_DELAY);
	if (s_has_latest_publication &&
	    xTaskGetTickCount() - s_latest_tick > pdMS_TO_TICKS(HTTP_STREAM_STALE_MS)) {
		last_sequence = s_latest_publication.sequence;
	}
	xSemaphoreGive(s_latest_mutex);

	while (true) {
		gnss_publication_t publication;

		if (latest_publication_copy_if_new(&publication, last_sequence)) {
			const stream_pacing_action_t action =
				stream_pacing_decide(&pacing,
						     stream_unacked_bytes(fd),
						     xTaskGetTickCount(),
						     pdMS_TO_TICKS(HTTP_STREAM_STALL_CLOSE_MS));

			if (action == STREAM_PACING_CLOSE) {
				ESP_LOGW(TAG, "stream worker %u: nothing acknowledged for %d ms, closing",
					 worker_index, HTTP_STREAM_STALL_CLOSE_MS);
				return ESP_ERR_TIMEOUT;
			}

			if (action == STREAM_PACING_WAIT) {
				/*
				 * last_sequence is left alone: the next pass sends whatever
				 * is newest by then, so positions never queue up behind an
				 * unacknowledged one.
				 */
				ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(HTTP_STREAM_PACING_POLL_MS));
				continue;
			}

			/*
			 * Do not hold s_latest_mutex during socket writes. A slow client
			 * must not block publication to the other stream worker.
			 */
			esp_err_t err = httpd_resp_send_chunk(req,
							     (const char *)publication.data,
							     publication.len);
			if (err != ESP_OK) {
				ESP_LOGI(TAG, "stream worker %u disconnected during send: %s",
					 worker_index, esp_err_to_name(err));
				return err;
			}

			/*
			 * Count only successful socket writes. The LED indicator task
			 * serializes GPIO access when two HTTP workers send concurrently.
			 */
			generic_led_packet_consumed();
			last_sequence = publication.sequence;
			continue;
		}

		/*
		 * Updates coalesce naturally. If several packets arrive while this
		 * worker is busy, its next loop sends the newest snapshot and skips
		 * obsolete intermediate points instead of building a backlog.
		 */
		ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(HTTP_DISCONNECT_CHECK_MS));
		if (!http_client_is_connected(req)) {
			ESP_LOGI(TAG, "stream worker %u client disconnected", worker_index);
			return ESP_FAIL;
		}
	}
}

static esp_err_t stream_request_queue(httpd_req_t *req, const char *content_type)
{
	httpd_req_t *copy = NULL;
	ESP_RETURN_ON_ERROR(httpd_req_async_handler_begin(req, &copy),
			    TAG,
			    "failed to clone async HTTP request");

	/*
	 * The counting semaphore is the fixed capacity limit. Resource exhaustion
	 * returns 503 immediately rather than allocating unbounded client state.
	 */
	if (xSemaphoreTake(s_http_worker_ready, 0) != pdTRUE) {
		httpd_req_async_handler_complete(copy);
		return ESP_ERR_NOT_FINISHED;
	}

	const http_async_request_t async_req = {
		.req = copy,
		.content_type = content_type,
	};

	if (xQueueSend(s_http_request_queue, &async_req, 0) != pdTRUE) {
		xSemaphoreGive(s_http_worker_ready);
		httpd_req_async_handler_complete(copy);
		return ESP_FAIL;
	}

	return ESP_OK;
}

static esp_err_t read_get_handler(httpd_req_t *req)
{
	if (stream_request_queue(req, "application/octet-stream") == ESP_OK) {
		return ESP_OK;
	}

	httpd_resp_set_status(req, "503 Service Unavailable");
	httpd_resp_set_type(req, "text/plain");
	httpd_resp_sendstr(req, "all stream workers are in use\n");
	return ESP_OK;
}

static const httpd_uri_t read_uri = {
	.uri = CONFIG_STREAM_ROUTE_STREAM,
	.method = HTTP_GET,
	.handler = read_get_handler,
};

/*
 * Same GNSS bytes as GET /stream. The only difference is the MIME type: a
 * browser refuses to render application/octet-stream inline and downloads it
 * instead, while text/plain displays in the tab and keeps appending live.
 */
static esp_err_t view_get_handler(httpd_req_t *req)
{
	if (stream_request_queue(req, "text/plain") == ESP_OK) {
		return ESP_OK;
	}

	httpd_resp_set_status(req, "503 Service Unavailable");
	httpd_resp_set_type(req, "text/plain");
	httpd_resp_sendstr(req, "all stream workers are in use\n");
	return ESP_OK;
}

static const httpd_uri_t view_uri = {
	.uri = CONFIG_STREAM_ROUTE_VIEW,
	.method = HTTP_GET,
	.handler = view_get_handler,
};

static esp_err_t write_request_queue(httpd_req_t *req)
{
	httpd_req_t *copy = NULL;

	/*
	 * Only one writer may own the parser override. Take capacity before cloning
	 * the async request so a rejected upload stays under HTTP daemon ownership.
	 */
	if (xSemaphoreTake(s_http_write_worker_ready, 0) != pdTRUE) {
		return ESP_ERR_NOT_FINISHED;
	}

	esp_err_t err = httpd_req_async_handler_begin(req, &copy);
	if (err != ESP_OK) {
		xSemaphoreGive(s_http_write_worker_ready);
		return err;
	}

	const http_async_request_t async_req = {
		.req = copy,
	};

	if (xQueueSend(s_http_write_request_queue, &async_req, 0) != pdTRUE) {
		xSemaphoreGive(s_http_write_worker_ready);
		httpd_req_async_handler_complete(copy);
		return ESP_FAIL;
	}

	return ESP_OK;
}

static esp_err_t write_post_handler(httpd_req_t *req)
{
	/*
	 * ESP-IDF's HTTP server does not currently decode chunked request bodies.
	 * A mock upload therefore needs a finite Content-Length, which curl adds
	 * automatically for --data-binary @file.
	 */
	if (req->content_len == 0) {
		httpd_resp_set_status(req, "411 Length Required");
		httpd_resp_set_type(req, "text/plain");
		httpd_resp_sendstr(req, "POST " CONFIG_STREAM_ROUTE_WRITE
					" requires a non-empty Content-Length body\n");
		return ESP_OK;
	}

	if (write_request_queue(req) == ESP_OK) {
		return ESP_OK;
	}

	httpd_resp_set_status(req, "409 Conflict");
	httpd_resp_set_type(req, "text/plain");
	httpd_resp_sendstr(req, "another GNSS writer is already active\n");
	return ESP_OK;
}

static const httpd_uri_t write_uri = {
	.uri = CONFIG_STREAM_ROUTE_WRITE,
	.method = HTTP_POST,
	.handler = write_post_handler,
};

static esp_err_t loopback_get_handler(httpd_req_t *req)
{
	const gnss_loopback_result_t result =
		gnss_uart_loopback_test(pdMS_TO_TICKS(5000));
	char body[48];

	if (result.detected) {
		snprintf(body, sizeof(body), "loopback=yes baud=%d\n", result.baud_rate);
	} else {
		snprintf(body, sizeof(body), "loopback=no\n");
	}

	httpd_resp_set_type(req, "text/plain");
	return httpd_resp_sendstr(req, body);
}

static const httpd_uri_t loopback_uri = {
	.uri = CONFIG_STREAM_ROUTE_GNSS_LOOPBACK,
	.method = HTTP_GET,
	.handler = loopback_get_handler,
};

/*
 * Device identity, so a client can tell which physical antenna it reached.
 *
 * The ESP32 derives every radio address from one factory base MAC: station is
 * the base, SoftAP is base+1, Bluetooth is base+2. A tablet joined to the
 * SoftAP therefore sees `mac_ap` as its BSSID and never the base, so both are
 * reported: `mac_ap` lets the caller confirm it is talking to the AP it is
 * actually associated with, `mac` is the stable device identity that matches
 * `esptool read_mac` and the per-device hardware-test logs.
 *
 * key=value lines, same shape as GET /flash/status and GET /gnss/loopback -
 * the existing tooling parses that shape, so it stays the contract here.
 */
static esp_err_t info_get_handler(httpd_req_t *req)
{
	uint8_t base_mac[6] = { 0 };
	uint8_t ap_mac[6] = { 0 };
	char body[224];
	unsigned keep_pending;
	bool keep_want;
	uint32_t keep_dropped;

	const esp_err_t base_err = esp_read_mac(base_mac, ESP_MAC_WIFI_STA);
	const esp_err_t ap_err = esp_read_mac(ap_mac, ESP_MAC_WIFI_SOFTAP);

	keep_counts(&keep_pending, &keep_want, &keep_dropped); /* /keep: the tablet reads it when asked */

	if (base_err != ESP_OK || ap_err != ESP_OK) {
		ESP_LOGE(TAG, "failed to read MAC addresses: base=%s ap=%s",
			 esp_err_to_name(base_err), esp_err_to_name(ap_err));
		httpd_resp_set_status(req, "500 Internal Server Error");
		httpd_resp_set_type(req, "text/plain");
		return httpd_resp_sendstr(req, "failed to read MAC addresses\n");
	}

	snprintf(body,
		 sizeof(body),
		 "mac=%02x:%02x:%02x:%02x:%02x:%02x\n"
		 "mac_ap=%02x:%02x:%02x:%02x:%02x:%02x\n"
		 "version=%s\n"
		 "keep_pending=%u\n"
		 "keep_want=%d\n",
		 base_mac[0], base_mac[1], base_mac[2], base_mac[3], base_mac[4], base_mac[5],
		 ap_mac[0], ap_mac[1], ap_mac[2], ap_mac[3], ap_mac[4], ap_mac[5],
		 app_version_string(), keep_pending, keep_want ? 1 : 0);

	httpd_resp_set_type(req, "text/plain");
	return httpd_resp_sendstr(req, body);
}

static const httpd_uri_t info_uri = {
	.uri = CONFIG_STREAM_ROUTE_INFO,
	.method = HTTP_GET,
	.handler = info_get_handler,
};

/*
 * GNSS module configuration (antenna <-> tablet contract): GET reports the
 * state, POST changes and saves the BeiDou choice. Both bodies are plain
 * key=value text; see gnss_config_text.h and README "GNSS module
 * configuration".
 */
#define GNSS_CONFIG_POST_WAIT_MS 4500

static esp_err_t gnss_config_send_status(httpd_req_t *req, const char *status_line,
					 const gnss_config_status_t *status)
{
	char body[GNSS_CONFIG_STATUS_TEXT_MAX];

	if (gnss_config_status_format(body, sizeof(body), status) == 0) {
		return httpd_resp_send_500(req);
	}

	httpd_resp_set_status(req, status_line);
	httpd_resp_set_type(req, "text/plain");
	httpd_resp_set_hdr(req, "Cache-Control", "no-store");
	return httpd_resp_sendstr(req, body);
}

static esp_err_t gnss_config_get_handler(httpd_req_t *req)
{
	gnss_config_status_t status;

	gnss_config_status_get(&status);
	ESP_LOGI(TAG, "GET %s: beidou=%d saved=%d module=%s", req->uri, status.beidou ? 1 : 0,
		 status.beidou_saved ? 1 : 0, gnss_module_state_name(status.module));
	return gnss_config_send_status(req, HTTPD_200, &status);
}

static esp_err_t gnss_config_send_error(httpd_req_t *req, const char *status_line,
					const char *reason)
{
	httpd_resp_set_status(req, status_line);
	httpd_resp_set_type(req, "text/plain");
	httpd_resp_set_hdr(req, "Cache-Control", "no-store");
	return httpd_resp_sendstr(req, reason);
}

static esp_err_t gnss_config_post_handler(httpd_req_t *req)
{
	char body[GNSS_CONFIG_BODY_MAX_LEN];
	size_t received = 0;
	gnss_beidou_choice_t choice;
	const char *reason = NULL;

	if (req->content_len > GNSS_CONFIG_BODY_MAX_LEN) {
		return gnss_config_send_error(req, "400 Bad Request",
					      "body too long (max 64 bytes)\n");
	}

	while (received < req->content_len) {
		const int ret = httpd_req_recv(req, body + received, req->content_len - received);
		if (ret == HTTPD_SOCK_ERR_TIMEOUT) {
			continue;
		}
		if (ret <= 0) {
			return ESP_FAIL;
		}
		received += (size_t)ret;
	}

	if (!gnss_config_body_parse(body, received, &choice, &reason)) {
		ESP_LOGW(TAG, "POST %s rejected: %.*s", req->uri, (int)received, body);
		return gnss_config_send_error(req, "400 Bad Request", reason);
	}
	ESP_LOGI(TAG, "POST %s: %.*s", req->uri, (int)received, body);

	/*
	 * Blocks this request for at most a few seconds while the module is
	 * reconfigured (a signal change restarts its GNSS engine). /stream and
	 * /view are served by their own worker tasks and keep flowing.
	 */
	gnss_config_status_t status;
	const esp_err_t err = gnss_config_beidou_set(choice,
						      pdMS_TO_TICKS(GNSS_CONFIG_POST_WAIT_MS),
						      &status);
	ESP_LOGI(TAG, "POST %s result: %s", req->uri, esp_err_to_name(err));
	if (err == ESP_ERR_INVALID_STATE) {
		return gnss_config_send_error(req, "409 Conflict",
					      "GNSS reconfiguration already running\n");
	}
	if (err == ESP_OK) {
		return gnss_config_send_status(req, HTTPD_200, &status);
	}
	if (err == ESP_FAIL || err == ESP_ERR_TIMEOUT) {
		/* Saved; the module did not confirm. Contract: report not_responding. */
		status.module = GNSS_MODULE_NOT_RESPONDING;
		return gnss_config_send_status(req, "503 Service Unavailable", &status);
	}

	ESP_LOGE(TAG, "saving BeiDou choice failed: %s", esp_err_to_name(err));
	return httpd_resp_send_500(req);
}

static const httpd_uri_t gnss_config_get_uri = {
	.uri = CONFIG_STREAM_ROUTE_GNSS_CONFIG,
	.method = HTTP_GET,
	.handler = gnss_config_get_handler,
};

static const httpd_uri_t gnss_config_post_uri = {
	.uri = CONFIG_STREAM_ROUTE_GNSS_CONFIG,
	.method = HTTP_POST,
	.handler = gnss_config_post_handler,
};

/*
 * GNSS module settings, tablet-driven (contract v2). GET reads every catalog
 * key from the module; POST stores NAME=value lines, applies and reads back.
 * See gnss_config_text.h and README "GNSS settings sync".
 */
#define GNSS_SETTINGS_WAIT_MS 4500
/* One NAV-SAT poll: the reply follows within one navigation epoch (100 ms at 10 Hz). */
#define GNSS_SATS_WAIT_MS 1500

static esp_err_t gnss_settings_send(httpd_req_t *req, const char *status_line,
				    gnss_settings_snapshot_t *snapshot)
{
	char *body = malloc(GNSS_SETTINGS_TEXT_MAX);
	if (body == NULL) {
		return httpd_resp_send_500(req);
	}

	/* contract 1.1: /keep status lines next to module, rate_hz and fix_hz */
	unsigned pending;
	uint32_t dropped;
	keep_counts(&pending, &snapshot->keep_want, &dropped);
	snapshot->keep_pending = pending;
	snapshot->keep_lines = true;
	const size_t len = gnss_settings_format(body, GNSS_SETTINGS_TEXT_MAX, snapshot);
	esp_err_t err;
	if (len == 0) {
		err = httpd_resp_send_500(req);
	} else {
		httpd_resp_set_status(req, status_line);
		httpd_resp_set_type(req, "text/plain");
		httpd_resp_set_hdr(req, "Cache-Control", "no-store");
		err = httpd_resp_send(req, body, (ssize_t)len);
	}
	free(body);
	return err;
}

static esp_err_t gnss_settings_get_handler(httpd_req_t *req)
{
	gnss_settings_snapshot_t *snapshot = calloc(1, sizeof(*snapshot));
	if (snapshot == NULL) {
		return httpd_resp_send_500(req);
	}

	const esp_err_t err = gnss_settings_read(snapshot, pdMS_TO_TICKS(GNSS_SETTINGS_WAIT_MS));
	ESP_LOGI(TAG, "GET %s: %s, module=%s", req->uri, esp_err_to_name(err),
		 gnss_module_state_name(snapshot->module));

	esp_err_t sent;
	if (err == ESP_ERR_INVALID_STATE) {
		sent = gnss_config_send_error(req, "409 Conflict",
					      "GNSS configuration pass running; retry\n");
	} else if (err == ESP_OK) {
		sent = gnss_settings_send(req, HTTPD_200, snapshot);
	} else {
		/* Contract: 503 carries no key lines. */
		memset(snapshot->state, 0, sizeof(snapshot->state));
		snapshot->module = GNSS_MODULE_NOT_RESPONDING;
		sent = gnss_settings_send(req, "503 Service Unavailable", snapshot);
	}
	free(snapshot);
	return sent;
}

/*
 * GET /gnss/sats: every satellite the module knows or tracks, from one UBX-NAV-SAT poll.
 * GGA's satellite field stops at 12; "used" here is the real count. JSON:
 *   {"itow_ms":..,"age_ms":..,"used":N,"tracked":N,"known":N,
 *    "sats":[{"sys":"G","id":5,"cno":42,"elev":35,"azim":120,"q":7,"used":1},...]}
 * sys: G GPS, S SBAS, E Galileo, C BeiDou, J QZSS, R GLONASS. tracked = cno > 0.
 * 409 while the module sleeps or a configuration pass runs (a poll would wake or disturb it),
 * 503 when the module does not answer.
 */
static esp_err_t gnss_sats_get_handler(httpd_req_t *req)
{
	static const char SYS[] = { 'G', 'S', 'E', 'C', '?', 'J', 'R' };
	gnss_sats_t *sats = calloc(1, sizeof(*sats));
	const size_t cap = 160 + GNSS_SATS_MAX * 72;
	char *body = malloc(cap);
	if (sats == NULL || body == NULL) {
		free(sats);
		free(body);
		return httpd_resp_send_500(req);
	}

	const esp_err_t err = gnss_sats_read(sats, pdMS_TO_TICKS(GNSS_SATS_WAIT_MS));
	esp_err_t sent;
	if (err == ESP_ERR_INVALID_STATE) {
		sent = gnss_config_send_error(req, "409 Conflict",
					      "GNSS module asleep or being configured; retry\n");
	} else if (err != ESP_OK) {
		sent = gnss_config_send_error(req, "503 Service Unavailable",
					      "no UBX-NAV-SAT reply from the GNSS module\n");
	} else {
		unsigned used = 0, tracked = 0;
		for (uint8_t i = 0; i < sats->count; i++) {
			used += sats->sat[i].used;
			tracked += sats->sat[i].cno > 0;
		}
		size_t len = (size_t)snprintf(body, cap,
			"{\"itow_ms\":%lu,\"age_ms\":%lu,\"used\":%u,\"tracked\":%u,\"known\":%u,\"sats\":[",
			(unsigned long)sats->itow_ms, (unsigned long)sats->age_ms, used, tracked,
			(unsigned)sats->count);
		for (uint8_t i = 0; i < sats->count && len < cap; i++) {
			const gnss_sat_t *s = &sats->sat[i];
			len += (size_t)snprintf(body + len, cap - len,
				"%s{\"sys\":\"%c\",\"id\":%u,\"cno\":%u,\"elev\":%d,\"azim\":%d,\"q\":%u,\"used\":%u}",
				i ? "," : "", s->gnss_id < sizeof(SYS) ? SYS[s->gnss_id] : '?',
				(unsigned)s->sv_id, (unsigned)s->cno, (int)s->elev, (int)s->azim,
				(unsigned)s->quality, (unsigned)s->used);
		}
		if (len < cap) {
			len += (size_t)snprintf(body + len, cap - len, "]}\n");
		}
		if (len >= cap) {
			sent = httpd_resp_send_500(req);
		} else {
			httpd_resp_set_type(req, "application/json");
			httpd_resp_set_hdr(req, "Cache-Control", "no-store");
			sent = httpd_resp_send(req, body, (ssize_t)len);
		}
	}
	ESP_LOGD(TAG, "GET %s: %s", req->uri, esp_err_to_name(err));
	free(sats);
	free(body);
	return sent;
}

static const httpd_uri_t gnss_sats_get_uri = {
	.uri = "/gnss/sats",
	.method = HTTP_GET,
	.handler = gnss_sats_get_handler,
};

static esp_err_t gnss_settings_post_handler(httpd_req_t *req)
{
	char reason[GNSS_SETTINGS_REASON_MAX];
	uint32_t values[GNSS_M10_MAX_SETTINGS] = { 0 };
	bool present[GNSS_M10_MAX_SETTINGS] = { false };
	bool reset = false;
	uint32_t filter_index = 0;
	bool filter_present = false;

	if (req->content_len > GNSS_SETTINGS_BODY_MAX_LEN) {
		return gnss_config_send_error(req, "400 Bad Request", "body too long (max 2048 bytes)\n");
	}

	char *body = malloc(req->content_len + 1);
	gnss_settings_snapshot_t *snapshot = calloc(1, sizeof(*snapshot));
	if (body == NULL || snapshot == NULL) {
		free(body);
		free(snapshot);
		return httpd_resp_send_500(req);
	}

	size_t received = 0;
	while (received < req->content_len) {
		const int ret = httpd_req_recv(req, body + received, req->content_len - received);
		if (ret == HTTPD_SOCK_ERR_TIMEOUT) {
			continue;
		}
		if (ret <= 0) {
			free(body);
			free(snapshot);
			return ESP_FAIL;
		}
		received += (size_t)ret;
	}

	if (!gnss_settings_parse(body, received, values, present, &reset, &filter_index,
				 &filter_present, reason, sizeof(reason))) {
		ESP_LOGW(TAG, "POST %s rejected: %s", req->uri, reason);
		free(body);
		free(snapshot);
		return gnss_config_send_error(req, "400 Bad Request", reason);
	}

	size_t keys = 0;
	for (size_t i = 0; i < GNSS_M10_MAX_SETTINGS; i++) {
		keys += present[i] ? 1 : 0;
	}
	ESP_LOGI(TAG, "POST %s: %s%u keys%s", req->uri, reset ? "reset, " : "", (unsigned)keys,
		 filter_present ? " + filtering index" : "");
	free(body);

	const esp_err_t err = gnss_settings_apply(values, present, reset, filter_index, filter_present,
						  pdMS_TO_TICKS(GNSS_SETTINGS_WAIT_MS), snapshot);
	ESP_LOGI(TAG, "POST %s result: %s", req->uri, esp_err_to_name(err));

	esp_err_t sent;
	if (err == ESP_ERR_INVALID_STATE) {
		sent = gnss_config_send_error(req, "409 Conflict",
					      "GNSS configuration pass running; retry\n");
	} else if (err == ESP_OK) {
		sent = gnss_settings_send(req, HTTPD_200, snapshot);
	} else if (err == ESP_FAIL || err == ESP_ERR_TIMEOUT) {
		sent = gnss_settings_send(req, "503 Service Unavailable", snapshot);
	} else {
		ESP_LOGE(TAG, "saving GNSS settings failed: %s", esp_err_to_name(err));
		sent = httpd_resp_send_500(req);
	}
	free(snapshot);
	return sent;
}

static const httpd_uri_t gnss_settings_get_uri = {
	.uri = CONFIG_STREAM_ROUTE_GNSS_SETTINGS,
	.method = HTTP_GET,
	.handler = gnss_settings_get_handler,
};

static const httpd_uri_t gnss_settings_post_uri = {
	.uri = CONFIG_STREAM_ROUTE_GNSS_SETTINGS,
	.method = HTTP_POST,
	.handler = gnss_settings_post_handler,
};

/* Logs requests for routes this firmware does not serve (e.g. /info from newer apps). */
static esp_err_t http_not_found_handler(httpd_req_t *req, httpd_err_code_t error)
{
	ESP_LOGI(TAG, "%s %s: 404 (no such route)", http_method_str(req->method), req->uri);
	return httpd_resp_send_err(req, HTTPD_404_NOT_FOUND, "no such route");
}

static void http_stream_worker_task(void *arg)
{
	const uint8_t worker_index = *(uint8_t *)arg;

	while (true) {
		http_async_request_t async_req;

		/* Signal capacity immediately before waiting for one owned request. */
		xSemaphoreGive(s_http_worker_ready);
		if (xQueueReceive(s_http_request_queue, &async_req, portMAX_DELAY) != pdTRUE) {
			continue;
		}

		generic_led_client_connected();
		const esp_err_t result = stream_response_send(async_req.req,
							      worker_index,
							      async_req.content_type);
		generic_led_client_disconnected();

		httpd_handle_t server = async_req.req->handle;
		const int fd = httpd_req_to_sockfd(async_req.req);

		/*
		 * Async completion returns socket ownership to the HTTP server after a
		 * disconnect or error. Forgetting this leaks the bounded worker pool.
		 */
		if (httpd_req_async_handler_complete(async_req.req) != ESP_OK) {
			ESP_LOGW(TAG, "worker %u failed to complete async request", worker_index);
		}

		/*
		 * A stalled tablet is still connected and the server would keep its
		 * socket open waiting for another request. Close it so the tablet sees
		 * the stream end and reconnects.
		 */
		if (result == ESP_ERR_TIMEOUT) {
			httpd_sess_trigger_close(server, fd);
		}
	}
}

static esp_err_t write_request_receive(httpd_req_t *req)
{
	uint8_t buffer[HTTP_WRITE_BUFFER_SIZE];
	size_t remaining = req->content_len;
	esp_err_t result = gnss_input_override_begin();

	if (result != ESP_OK) {
		httpd_resp_set_status(req, "409 Conflict");
		httpd_resp_set_type(req, "text/plain");
		httpd_resp_sendstr(req, "GNSS input override is already active\n");
		return ESP_OK;
	}

	ESP_LOGI(TAG, "GNSS writer connected with %u-byte body",
		 (unsigned int)remaining);

	while (remaining > 0) {
		const size_t requested = remaining < sizeof(buffer) ? remaining : sizeof(buffer);
		const int received = httpd_req_recv(req, (char *)buffer, requested);

		/*
		 * A paced mock stream may intentionally pause between chunks. Keep its
		 * parser override until bytes resume or the socket reports a hard error.
		 */
		if (received == HTTPD_SOCK_ERR_TIMEOUT) {
			continue;
		}

		if (received <= 0) {
			ESP_LOGW(TAG, "GNSS writer disconnected with %u bytes remaining",
				 (unsigned int)remaining);
			result = ESP_FAIL;
			break;
		}

		result = gnss_input_override_feed(buffer, (size_t)received);
		if (result != ESP_OK) {
			ESP_LOGE(TAG, "GNSS override feed failed: %s", esp_err_to_name(result));
			break;
		}

		remaining -= (size_t)received;
	}

	/*
	 * Ending the override synchronously flushes the best uploaded candidate
	 * before UART2 parser ownership resumes, including for very small files.
	 */
	gnss_input_override_end();

	if (result != ESP_OK) {
		return result;
	}

	ESP_LOGI(TAG, "GNSS writer upload complete");
	httpd_resp_set_type(req, "text/plain");
	return httpd_resp_sendstr(req, "GNSS mock stream accepted\n");
}

static void http_write_worker_task(void *arg)
{
	while (true) {
		http_async_request_t async_req;

		xSemaphoreGive(s_http_write_worker_ready);
		if (xQueueReceive(s_http_write_request_queue, &async_req, portMAX_DELAY) != pdTRUE) {
			continue;
		}

		write_request_receive(async_req.req);

		if (httpd_req_async_handler_complete(async_req.req) != ESP_OK) {
			ESP_LOGW(TAG, "write worker failed to complete async request");
		}
	}
}

static void http_stack_task(void *arg)
{
	gnss_publication_t publication;

	while (true) {
		if (!gnss_publication_receive(&publication, portMAX_DELAY)) {
			continue;
		}

		/* Copy first, then wake workers. The mutex is never held during I/O. */
		xSemaphoreTake(s_latest_mutex, portMAX_DELAY);
		s_latest_publication = publication;
		s_has_latest_publication = true;
		s_latest_tick = xTaskGetTickCount();
		xSemaphoreGive(s_latest_mutex);

		for (size_t index = 0; index < CONFIG_STREAM_MAX_HTTP_CLIENTS; index++) {
			if (s_worker_handles[index] != NULL) {
				xTaskNotifyGive(s_worker_handles[index]);
			}
		}
	}
}

esp_err_t http_stream_stack_init(void)
{
	s_http_request_queue = xQueueCreate(HTTP_REQUEST_QUEUE_LENGTH,
					   sizeof(http_async_request_t));
	s_http_write_request_queue = xQueueCreate(HTTP_WRITE_REQUEST_QUEUE_LENGTH,
						 sizeof(http_async_request_t));
	s_http_worker_ready = xSemaphoreCreateCounting(CONFIG_STREAM_MAX_HTTP_CLIENTS, 0);
	s_http_write_worker_ready = xSemaphoreCreateBinary();
	s_latest_mutex = xSemaphoreCreateMutex();
	if (s_http_request_queue == NULL ||
	    s_http_write_request_queue == NULL ||
	    s_http_worker_ready == NULL ||
	    s_http_write_worker_ready == NULL ||
	    s_latest_mutex == NULL) {
		return ESP_ERR_NO_MEM;
	}

	httpd_config_t config = HTTPD_DEFAULT_CONFIG();

	/*
	 * Reserve sockets for two /stream-or-/view clients (they share the same
	 * bounded worker pool), one /write client, one /flash client, one /log
	 * client, and one excess request that can receive an HTTP error. Wi-Fi
	 * station count and HTTP socket count are separate limits.
	 */
	config.lru_purge_enable = false;
	/*
	 * Twenty-three handlers are registered below: /stream, /view, /write, /gnss/loopback, /info,
	 * GET+POST /gnss/config, GET+POST /gnss/settings, /gnss/sats, GET+POST /fusion/settings,
	 * /fusion/status, GET+POST /keep, four OTA routes, /log, /blackbox, /power, /power/status.
	 * One spare: raise this with the next route, or ESP_ERROR_CHECK trips at boot.
	 */
#if CONFIG_POWER_TEST_HOOKS
	config.max_uri_handlers = 25; /* plus POST /test (bench test builds only) */
#else
	config.max_uri_handlers = 24;
#endif
	config.max_open_sockets = CONFIG_STREAM_MAX_HTTP_CLIENTS + 4;

	httpd_handle_t server = NULL;
	ESP_LOGI(TAG, "starting HTTP server on port %d for %d read clients and one writer",
		 config.server_port, CONFIG_STREAM_MAX_HTTP_CLIENTS);
	ESP_ERROR_CHECK(httpd_start(&server, &config));
	ESP_ERROR_CHECK(httpd_register_uri_handler(server, &read_uri));
	ESP_ERROR_CHECK(httpd_register_uri_handler(server, &view_uri));
	ESP_ERROR_CHECK(httpd_register_uri_handler(server, &write_uri));
	ESP_ERROR_CHECK(httpd_register_uri_handler(server, &loopback_uri));
	ESP_ERROR_CHECK(httpd_register_uri_handler(server, &info_uri));
	ESP_ERROR_CHECK(httpd_register_uri_handler(server, &gnss_config_get_uri));
	ESP_ERROR_CHECK(httpd_register_uri_handler(server, &gnss_config_post_uri));
	ESP_ERROR_CHECK(httpd_register_uri_handler(server, &gnss_settings_get_uri));
	ESP_ERROR_CHECK(httpd_register_uri_handler(server, &gnss_settings_post_uri));
	ESP_ERROR_CHECK(httpd_register_uri_handler(server, &gnss_sats_get_uri));
	ESP_ERROR_CHECK(fusion_http_register(server));
	ESP_ERROR_CHECK(keep_register_http_handlers(server));
	ESP_ERROR_CHECK(httpd_register_err_handler(server, HTTPD_404_NOT_FOUND, http_not_found_handler));
	ESP_ERROR_CHECK(ota_update_register_http_handlers(server));
	ESP_ERROR_CHECK(log_stream_register_http_handlers(server));
	ESP_ERROR_CHECK(blackbox_register_http_handlers(server));
	ESP_ERROR_CHECK(power_save_register_http_handlers(server));
	ESP_ERROR_CHECK(test_hooks_register_http_handlers(server));

	return ESP_OK;
}

esp_err_t http_stream_start_tasks(void)
{
	for (uint8_t index = 0; index < CONFIG_STREAM_MAX_HTTP_CLIENTS; index++) {
		s_worker_indexes[index] = index;

		BaseType_t created = xTaskCreatePinnedToCore(http_stream_worker_task,
							    "http_worker",
							    HTTP_WORKER_TASK_STACK_SIZE,
							    &s_worker_indexes[index],
							    HTTP_WORKER_TASK_PRIORITY,
							    &s_worker_handles[index],
							    tskNO_AFFINITY);
		if (created != pdPASS) {
			return ESP_ERR_NO_MEM;
		}
	}

	BaseType_t created = xTaskCreatePinnedToCore(http_write_worker_task,
						    "http_write",
						    HTTP_WRITE_WORKER_TASK_STACK_SIZE,
						    NULL,
						    HTTP_WRITE_WORKER_TASK_PRIORITY,
						    NULL,
						    tskNO_AFFINITY);
	if (created != pdPASS) {
		return ESP_ERR_NO_MEM;
	}

	created = xTaskCreatePinnedToCore(http_stack_task,
						    "http_stack",
						    HTTP_STACK_TASK_STACK_SIZE,
						    NULL,
						    HTTP_STACK_TASK_PRIORITY,
						    NULL,
						    tskNO_AFFINITY);
	return created == pdPASS ? ESP_OK : ESP_ERR_NO_MEM;
}
