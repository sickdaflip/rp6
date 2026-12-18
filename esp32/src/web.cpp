/*
 * RP6 WiFi bridge - HTTP API, web socket and camera stream
 * Copyright (c) 2026 Philipp Breitsprecher
 * SPDX-License-Identifier: MIT
 *
 * Port 80
 *   GET  /                 web app (gzip)
 *   GET  /ws               web socket: binary frames = RP6 serial data,
 *                          text frames = JSON events; client sends "t<text>"
 *                          to write <text> to the RP6
 *   GET  /api/status       JSON status
 *   POST /api/rp6/upload   body = page aligned flash image,
 *                          query start=<addr>&run=0|1&hs=0|1&force=0|1
 *   POST /api/rp6/info     reads the bootloader id (result as web socket event)
 *   POST /api/rp6/start    reset and start the program
 *   POST /api/rp6/reset    reset, the RP6 then waits in its bootloader
 *   GET  /api/wifi/scan    networks around
 *   POST /api/wifi         ssid=..&pass=.. (form encoded)
 *   GET  /api/cam          camera settings, POST ?key=..&value=..
 *   GET  /capture          single JPEG
 *   GET  /api/i2c          I2C bus scan
 *   POST /api/ota          body = ESP firmware .bin
 *   POST /api/ota/github   download the current firmware from GitHub Pages and flash it
 *   POST /api/restart
 * Port 81
 *   GET  /stream           MJPEG stream
 */
#include "web.h"
#include "camera.h"
#include "config.h"
#include "net.h"
#include "rp6_link.h"
#include "web_index.h"
#include <HTTPClient.h>
#include <Update.h>
#include <WiFiClientSecure.h>
#include <WiFi.h>
#include <Wire.h>
#include <esp_camera.h>
#include <esp_http_server.h>

namespace web {

static httpd_handle_t server;
static httpd_handle_t streamServer;

/*****************************************************************************/
// Serial backlog, so a freshly opened page shows the recent output

static const size_t BACKLOG_SIZE = 4096;
static uint8_t backlog[BACKLOG_SIZE];
static size_t backlogHead, backlogUsed;
static portMUX_TYPE backlogMux = portMUX_INITIALIZER_UNLOCKED;

static void backlogAdd(const uint8_t *data, size_t len)
{
	portENTER_CRITICAL(&backlogMux);
	for (size_t i = 0; i < len; i++) {
		backlog[backlogHead] = data[i];
		backlogHead = (backlogHead + 1) % BACKLOG_SIZE;
	}
	backlogUsed = min(BACKLOG_SIZE, backlogUsed + len);
	portEXIT_CRITICAL(&backlogMux);
}

static size_t backlogCopy(uint8_t *out)
{
	portENTER_CRITICAL(&backlogMux);
	size_t n = backlogUsed;
	size_t start = (backlogHead + BACKLOG_SIZE - n) % BACKLOG_SIZE;
	for (size_t i = 0; i < n; i++) out[i] = backlog[(start + i) % BACKLOG_SIZE];
	portEXIT_CRITICAL(&backlogMux);
	return n;
}

/*****************************************************************************/
// Web socket broadcast (frames are sent from the HTTP server task)

struct Outgoing {
	httpd_ws_type_t type;
	int fd;              // -1 = all clients
	size_t len;
	uint8_t data[];
};

static void sendWork(void *arg)
{
	Outgoing *o = (Outgoing *)arg;
	httpd_ws_frame_t frame = {};
	frame.type = o->type;
	frame.payload = o->data;
	frame.len = o->len;
	frame.final = true;
	size_t fds = 8;
	int clients[8];
	if (httpd_get_client_list(server, &fds, clients) == ESP_OK) {
		for (size_t i = 0; i < fds; i++) {
			if (o->fd >= 0 && clients[i] != o->fd) continue;
			if (httpd_ws_get_fd_info(server, clients[i]) == HTTPD_WS_CLIENT_WEBSOCKET)
				httpd_ws_send_frame_async(server, clients[i], &frame);
		}
	}
	free(o);
}

static void queueFrame(httpd_ws_type_t type, const uint8_t *data, size_t len, int fd = -1)
{
	if (!server) return;
	Outgoing *o = (Outgoing *)malloc(sizeof(Outgoing) + len);
	if (!o) return;
	o->type = type;
	o->fd = fd;
	o->len = len;
	memcpy(o->data, data, len);
	if (httpd_queue_work(server, sendWork, o) != ESP_OK) free(o);
}

void broadcastSerial(const uint8_t *data, size_t len)
{
	backlogAdd(data, len);
	queueFrame(HTTPD_WS_TYPE_BINARY, data, len);
}

void broadcastEvent(const char *json)
{
	queueFrame(HTTPD_WS_TYPE_TEXT, (const uint8_t *)json, strlen(json));
}

uint8_t clientCount()
{
	if (!server) return 0;
	size_t fds = 8;
	int clients[8];
	uint8_t n = 0;
	if (httpd_get_client_list(server, &fds, clients) != ESP_OK) return 0;
	for (size_t i = 0; i < fds; i++)
		if (httpd_ws_get_fd_info(server, clients[i]) == HTTPD_WS_CLIENT_WEBSOCKET) n++;
	return n;
}

/*****************************************************************************/
// Helpers

static esp_err_t sendJson(httpd_req_t *req, const String &json, const char *status = "200 OK")
{
	httpd_resp_set_status(req, status);
	httpd_resp_set_type(req, "application/json");
	httpd_resp_set_hdr(req, "Cache-Control", "no-store");
	return httpd_resp_send(req, json.c_str(), json.length());
}

static esp_err_t sendError(httpd_req_t *req, const char *status, const char *key)
{
	return sendJson(req, String("{\"ok\":false,\"err\":\"") + key + "\"}", status);
}

static String queryParam(httpd_req_t *req, const char *key, const char *fallback = "")
{
	char query[160], value[64];
	if (httpd_req_get_url_query_str(req, query, sizeof query) != ESP_OK) return fallback;
	if (httpd_query_key_value(query, key, value, sizeof value) != ESP_OK) return fallback;
	return value;
}

static String urlDecode(const char *s)
{
	String out;
	for (; *s; s++) {
		if (*s == '+') {
			out += ' ';
		} else if (*s == '%' && isxdigit((uint8_t)s[1]) && isxdigit((uint8_t)s[2])) {
			char hex[3] = {s[1], s[2], 0};
			out += (char)strtol(hex, nullptr, 16);
			s += 2;
		} else {
			out += *s;
		}
	}
	return out;
}

/* Reads a small request body into a string (form data, text). */
static bool readBody(httpd_req_t *req, String &out, size_t max = 1024)
{
	if (req->content_len > max) return false;
	out.reserve(req->content_len);
	char buf[256];
	size_t left = req->content_len;
	while (left) {
		int n = httpd_req_recv(req, buf, min(left, sizeof buf));
		if (n == HTTPD_SOCK_ERR_TIMEOUT) continue;
		if (n <= 0) return false;
		out.concat(buf, n);
		left -= n;
	}
	return true;
}

/*****************************************************************************/
// Handlers

static esp_err_t handleIndex(httpd_req_t *req)
{
	httpd_resp_set_type(req, "text/html");
	httpd_resp_set_hdr(req, "Content-Encoding", "gzip");
	httpd_resp_set_hdr(req, "Cache-Control", "no-cache");
	return httpd_resp_send(req, (const char *)WEB_INDEX_GZ, WEB_INDEX_GZ_LEN);
}

/* Unknown paths: captive portal on the access point, 404 otherwise. */
static esp_err_t handleNotFound(httpd_req_t *req, httpd_err_code_t)
{
	if (net::apActive()) {
		httpd_resp_set_status(req, "302 Found");
		httpd_resp_set_hdr(req, "Location", "http://192.168.4.1/");
		return httpd_resp_send(req, nullptr, 0);
	}
	httpd_resp_send_err(req, HTTPD_404_NOT_FOUND, "Not found");
	return ESP_FAIL;
}

static esp_err_t handleWs(httpd_req_t *req)
{
	if (req->method == HTTP_GET) {
		/* Handshake done: greet the client and replay the recent serial output. */
		int fd = httpd_req_to_sockfd(req);
		char hello[96];
		snprintf(hello, sizeof hello, "{\"ev\":\"hello\",\"fw\":\"%s\",\"busy\":%s}", FW_VERSION,
		         rp6::busy() ? "true" : "false");
		queueFrame(HTTPD_WS_TYPE_TEXT, (const uint8_t *)hello, strlen(hello), fd);
		uint8_t *copy = (uint8_t *)malloc(BACKLOG_SIZE);
		if (copy) {
			size_t n = backlogCopy(copy);
			if (n) queueFrame(HTTPD_WS_TYPE_BINARY, copy, n, fd);
			free(copy);
		}
		return ESP_OK;
	}
	httpd_ws_frame_t frame = {};
	if (httpd_ws_recv_frame(req, &frame, 0) != ESP_OK) return ESP_FAIL;
	if (frame.len == 0 || frame.len > 512) return ESP_OK;
	uint8_t buf[513];
	frame.payload = buf;
	if (httpd_ws_recv_frame(req, &frame, frame.len) != ESP_OK) return ESP_FAIL;
	if (frame.type == HTTPD_WS_TYPE_TEXT && buf[0] == 't') rp6::write(buf + 1, frame.len - 1);
	return ESP_OK;
}

static esp_err_t handleStatus(httpd_req_t *req)
{
	cam::Settings c = cam::get();
	String j = "{";
	j += "\"fw\":\"" FW_VERSION "\",\"name\":\"" FW_NAME "\"";
	j += ",\"uptime\":" + String(millis() / 1000);
	j += ",\"heap\":" + String(ESP.getFreeHeap());
	j += ",\"psram\":" + String(ESP.getFreePsram());
	j += ",\"wifi\":{\"sta\":" + String(net::staConnected() ? "true" : "false");
	j += ",\"ap\":" + String(net::apActive() ? "true" : "false");
	j += ",\"ssid\":\"" + net::staSsid() + "\",\"apSsid\":\"" + net::apSsid() + "\"";
	j += ",\"ip\":\"" + net::ip() + "\",\"rssi\":" + String(net::rssi()) + "}";
	j += ",\"cam\":{\"ok\":" + String(cam::ok() ? "true" : "false");
	j += ",\"sensor\":\"" + String(cam::sensorName()) + "\"";
	j += ",\"framesize\":" + String(c.frameSize) + ",\"quality\":" + String(c.quality);
	j += ",\"vflip\":" + String(c.vflip ? 1 : 0) + ",\"hmirror\":" + String(c.hmirror ? 1 : 0);
	j += ",\"brightness\":" + String(c.brightness);
	char errHex[12];
	snprintf(errHex, sizeof errHex, "0x%x", cam::error());
	j += ",\"err\":\"" + String(errHex) + "\",\"psram\":" + String(psramFound() ? "true" : "false");
	j += ",\"probe\":\"" + cam::probe() + "\"";
	j += ",\"soft\":" + String(cam::softwareJpeg() ? "true" : "false") + ",\"max\":" + String(cam::maxFrameSize()) + "}";
	j += ",\"rp6\":{\"busy\":" + String(rp6::busy() ? "true" : "false");
	j += ",\"int1\":" + String(rp6::int1() ? 1 : 0) + ",\"baud\":" + String(RP6_BAUD) + "}";
	j += ",\"clients\":" + String(clientCount());
	j += "}";
	return sendJson(req, j);
}

static esp_err_t handleUpload(httpd_req_t *req)
{
	if (rp6::busy()) return sendError(req, "409 Conflict", "err.busy");
	size_t len = req->content_len;
	if (len == 0 || len > MAX_IMAGE_BYTES || len % 256) return sendError(req, "400 Bad Request", "err.imageSize");
	uint32_t start = strtoul(queryParam(req, "start", "0").c_str(), nullptr, 0);
	if (start % 256) return sendError(req, "400 Bad Request", "err.imageSize");

	uint8_t *data = (uint8_t *)ps_malloc(len);
	if (!data) data = (uint8_t *)malloc(len);
	if (!data) return sendError(req, "500 Internal Server Error", "err.memory");
	size_t got = 0;
	while (got < len) {
		int n = httpd_req_recv(req, (char *)data + got, len - got);
		if (n == HTTPD_SOCK_ERR_TIMEOUT) continue;
		if (n <= 0) {
			free(data);
			return ESP_FAIL;
		}
		got += n;
	}
	Rp6UploadJob job;
	job.data = data;
	job.start = start;
	job.length = len;
	job.highSpeed = queryParam(req, "hs") == "1";
	job.startAfter = queryParam(req, "run", "1") == "1";
	job.ignoreLowBattery = queryParam(req, "force") == "1";
	if (!rp6::startUpload(job)) {
		free(data);
		return sendError(req, "409 Conflict", "err.busy");
	}
	return sendJson(req, "{\"ok\":true}", "202 Accepted");
}

static esp_err_t handleInfo(httpd_req_t *req)
{
	if (!rp6::startInfo()) return sendError(req, "409 Conflict", "err.busy");
	return sendJson(req, "{\"ok\":true}", "202 Accepted");
}

static esp_err_t handleStart(httpd_req_t *req)
{
	if (!rp6::startProgram()) return sendError(req, "409 Conflict", "err.busy");
	return sendJson(req, "{\"ok\":true}", "202 Accepted");
}

static esp_err_t handleReset(httpd_req_t *req)
{
	if (rp6::busy()) return sendError(req, "409 Conflict", "err.busy");
	rp6::reset();
	return sendJson(req, "{\"ok\":true}");
}

static esp_err_t handleScan(httpd_req_t *req)
{
	return sendJson(req, net::scanJson());
}

static esp_err_t handleWifi(httpd_req_t *req)
{
	String body;
	if (!readBody(req, body)) return sendError(req, "400 Bad Request", "err.body");
	char ssid[96] = "", pass[96] = "";
	httpd_query_key_value(body.c_str(), "ssid", ssid, sizeof ssid);
	httpd_query_key_value(body.c_str(), "pass", pass, sizeof pass);
	String s = urlDecode(ssid), p = urlDecode(pass);
	sendJson(req, "{\"ok\":true}");
	delay(200);
	net::setCredentials(s, p);
	return ESP_OK;
}

static esp_err_t handleCam(httpd_req_t *req)
{
	if (req->method == HTTP_POST) {
		String key = queryParam(req, "key");
		int value = queryParam(req, "value", "0").toInt();
		if (!cam::ok() || !cam::set(key.c_str(), value)) return sendError(req, "400 Bad Request", "err.cam");
	}
	return handleStatus(req);
}

static esp_err_t handleCapture(httpd_req_t *req)
{
	if (!cam::ok()) return sendError(req, "503 Service Unavailable", "err.cam");
	cam::Frame f;
	if (!cam::grab(f)) return sendError(req, "503 Service Unavailable", "err.cam");
	httpd_resp_set_type(req, "image/jpeg");
	httpd_resp_set_hdr(req, "Content-Disposition", "inline; filename=rp6.jpg");
	httpd_resp_set_hdr(req, "Cache-Control", "no-store");
	esp_err_t r = httpd_resp_send(req, (const char *)f.buf, f.len);
	cam::release(f);
	return r;
}

static esp_err_t handleI2c(httpd_req_t *req)
{
	static bool started;
	if (!started) {
		Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, 100000);
		started = true;
	}
	String j = "{\"ok\":true,\"found\":[";
	bool first = true;
	for (uint8_t a = 1; a < 127; a++) {
		Wire.beginTransmission(a);
		if (Wire.endTransmission() == 0) {
			if (!first) j += ',';
			j += String(a);
			first = false;
		}
	}
	j += "]}";
	return sendJson(req, j);
}

static void restartLater()
{
	xTaskCreate([](void *) {
		vTaskDelay(pdMS_TO_TICKS(800));
		ESP.restart();
	}, "restart", 2048, nullptr, 1, nullptr);
}

static esp_err_t handleOta(httpd_req_t *req)
{
	if (rp6::busy()) return sendError(req, "409 Conflict", "err.busy");
	cam::stop();
	if (!Update.begin(req->content_len)) return sendError(req, "400 Bad Request", "err.otaBegin");
	char *buf = (char *)malloc(4096);
	if (!buf) return sendError(req, "500 Internal Server Error", "err.memory");
	size_t left = req->content_len;
	while (left) {
		int n = httpd_req_recv(req, buf, min(left, (size_t)4096));
		if (n == HTTPD_SOCK_ERR_TIMEOUT) continue;
		if (n <= 0 || Update.write((uint8_t *)buf, n) != (size_t)n) {
			free(buf);
			Update.abort();
			return sendError(req, "400 Bad Request", "err.otaWrite");
		}
		left -= n;
	}
	free(buf);
	if (!Update.end(true)) return sendError(req, "400 Bad Request", "err.otaEnd");
	sendJson(req, "{\"ok\":true}");
	restartLater();
	return ESP_OK;
}

/* Download the current firmware from the GitHub Pages site and flash it. */
static volatile bool githubBusy;

static void githubTask(void *)
{
	const char *err = nullptr;
	{
		WiFiClientSecure tls;
		tls.setInsecure();   // public file, integrity is checked by Update (image header + checksum)
		HTTPClient http;
		http.setFollowRedirects(HTTPC_STRICT_FOLLOW_REDIRECTS);
		http.setTimeout(15000);
		String url = String(OTA_URL) + "?t=" + String(millis());
		if (!http.begin(tls, url)) {
			err = "err.net";
		} else {
			int code = http.GET();
			int len = http.getSize();
			log_i("github ota: HTTP %d, %d bytes, heap %u", code, len, ESP.getFreeHeap());
			if (code != 200 || len <= 0) err = "err.net";
			else if ((cam::stop(), !Update.begin(len))) err = "err.otaBegin";
			else {
				WiFiClient *stream = http.getStreamPtr();
				uint8_t buf[2048];
				int done = 0, lastPct = -1;
				uint32_t idle = millis();
				while (done < len && millis() - idle < 15000) {
					int n = stream->available();
					if (n <= 0) {
						delay(5);
						continue;
					}
					n = stream->readBytes(buf, min(n, (int)sizeof buf));
					if (Update.write(buf, n) != (size_t)n) { err = "err.otaWrite"; break; }
					done += n;
					idle = millis();
					int pct = (int)((int64_t)done * 100 / len);
					if (pct != lastPct && pct % 5 == 0) {
						char ev[48];
						snprintf(ev, sizeof ev, "{\"ev\":\"ota\",\"pct\":%d}", pct);
						broadcastEvent(ev);
						lastPct = pct;
					}
				}
				if (!err && done < len) err = "err.otaWrite";
				if (err) Update.abort();
				else if (!Update.end(true)) err = "err.otaEnd";
			}
			http.end();
		}
	}
	char ev[64];
	snprintf(ev, sizeof ev, "{\"ev\":\"otaDone\",\"ok\":%s,\"err\":\"%s\"}", err ? "false" : "true", err ? err : "");
	broadcastEvent(ev);
	githubBusy = false;
	if (!err) {
		vTaskDelay(pdMS_TO_TICKS(1500));
		ESP.restart();
	}
	vTaskDelete(nullptr);
}

static esp_err_t handleOtaGithub(httpd_req_t *req)
{
	if (rp6::busy() || githubBusy) return sendError(req, "409 Conflict", "err.busy");
	if (!net::staConnected()) return sendError(req, "409 Conflict", "err.noInternet");
	githubBusy = true;
	if (xTaskCreatePinnedToCore(githubTask, "otagh", 12288, nullptr, 2, nullptr, 1) != pdPASS) {
		githubBusy = false;
		return sendError(req, "500 Internal Server Error", "err.memory");
	}
	return sendJson(req, "{\"ok\":true}", "202 Accepted");
}

static esp_err_t handleRestart(httpd_req_t *req)
{
	sendJson(req, "{\"ok\":true}");
	restartLater();
	return ESP_OK;
}

/*****************************************************************************/
// MJPEG stream on port 81

#define PART_BOUNDARY "rp6frame"
static const char *STREAM_TYPE = "multipart/x-mixed-replace;boundary=" PART_BOUNDARY;
static const char *STREAM_BOUNDARY = "\r\n--" PART_BOUNDARY "\r\n";

static esp_err_t handleStream(httpd_req_t *req)
{
	if (!cam::ok()) return sendError(req, "503 Service Unavailable", "err.cam");
	httpd_resp_set_type(req, STREAM_TYPE);
	httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
	httpd_resp_set_hdr(req, "Cache-Control", "no-store");
	char head[96];
	for (;;) {
		cam::Frame f;
		if (!cam::grab(f)) return ESP_FAIL;
		int hl = snprintf(head, sizeof head, "Content-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n", f.len);
		esp_err_t r = httpd_resp_send_chunk(req, STREAM_BOUNDARY, strlen(STREAM_BOUNDARY));
		if (r == ESP_OK) r = httpd_resp_send_chunk(req, head, hl);
		if (r == ESP_OK) r = httpd_resp_send_chunk(req, (const char *)f.buf, f.len);
		cam::release(f);
		if (r != ESP_OK) return ESP_FAIL;   // client went away
	}
}

/*****************************************************************************/

static void route(const char *uri, httpd_method_t method, esp_err_t (*fn)(httpd_req_t *), bool ws = false)
{
	httpd_uri_t u = {};
	u.uri = uri;
	u.method = method;
	u.handler = fn;
	u.is_websocket = ws;
	httpd_register_uri_handler(server, &u);
}

void begin()
{
	httpd_config_t c = HTTPD_DEFAULT_CONFIG();
	c.server_port = 80;
	c.ctrl_port = 32768;
	c.max_uri_handlers = 24;
	c.max_open_sockets = 8;
	c.stack_size = 8192;
	c.lru_purge_enable = true;
	c.recv_wait_timeout = 10;
	c.send_wait_timeout = 10;
	c.core_id = 0;
	if (httpd_start(&server, &c) != ESP_OK) {
		log_e("http server failed");
		return;
	}
	route("/", HTTP_GET, handleIndex);
	route("/ws", HTTP_GET, handleWs, true);
	route("/api/status", HTTP_GET, handleStatus);
	route("/api/rp6/upload", HTTP_POST, handleUpload);
	route("/api/rp6/info", HTTP_POST, handleInfo);
	route("/api/rp6/start", HTTP_POST, handleStart);
	route("/api/rp6/reset", HTTP_POST, handleReset);
	route("/api/wifi/scan", HTTP_GET, handleScan);
	route("/api/wifi", HTTP_POST, handleWifi);
	route("/api/cam", HTTP_GET, handleCam);
	route("/api/cam", HTTP_POST, handleCam);
	route("/capture", HTTP_GET, handleCapture);
	route("/api/i2c", HTTP_GET, handleI2c);
	route("/api/ota", HTTP_POST, handleOta);
	route("/api/restart", HTTP_POST, handleRestart);
	route("/api/ota/github", HTTP_POST, handleOtaGithub);
	httpd_register_err_handler(server, HTTPD_404_NOT_FOUND, handleNotFound);

	httpd_config_t s = HTTPD_DEFAULT_CONFIG();
	s.server_port = 81;
	s.ctrl_port = 32769;
	s.max_open_sockets = 3;
	s.lru_purge_enable = true;
	s.core_id = 1;
	if (httpd_start(&streamServer, &s) == ESP_OK) {
		httpd_uri_t u = {};
		u.uri = "/stream";
		u.method = HTTP_GET;
		u.handler = handleStream;
		httpd_register_uri_handler(streamServer, &u);
	}
}

}  // namespace web
