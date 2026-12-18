/*
 * RP6 WiFi bridge - serial link, reset line and bootloader protocol
 * Copyright (c) 2026 Philipp Breitsprecher
 * SPDX-License-Identifier: MIT
 *
 * The protocol is the same one the RP6 Web Loader speaks over USB:
 *   reset -> "[RP6BOOT]" -> 'H' (9 byte id) -> 0x95 (battery) ->
 *   optional '5' high speed -> 'I' 'g' 'K' -> pages of 256 bytes framed as
 *   AA 80 aH aM <data> crcLo crcHi AA, answered with B/M and ]/D8/c ->
 *   final '[' -> 0x00, then 's' starts the application.
 */
#include "rp6_link.h"
#include "config.h"

namespace rp6 {

static Rp6DataFn dataFn;
static Rp6EventFn eventFn;
static volatile bool sessionActive;
static SemaphoreHandle_t txLock;
static int lastInt1 = -1;

static const char *boardName(uint8_t id)
{
	switch (id) {
	case 1: return "RP6 Robot Base";
	case 2: return "RP6 Control M32";
	case 3: return "RP6 Generic Expansion";
	case 4: return "Robot Arm";
	case 5: return "Caterpillar Robot";
	case 6: return "Wild Thumper MAIN";
	case 7: return "Wild Thumper MOTOR";
	case 8: return "RP6 M256 WIFI";
	case 9: return "RP6 M256 WIFI MULTI";
	case 10: return "Robot Arm v3";
	default: return "unknown";
	}
}

static uint32_t memEnd(uint8_t id)
{
	return (id == 1 || id == 2) ? 0x7800 : 0;   // upload only for Base and M32
}

static void event(const char *fmt, ...)
{
	if (!eventFn) return;
	char buf[256];
	va_list ap;
	va_start(ap, fmt);
	vsnprintf(buf, sizeof buf, fmt, ap);
	va_end(ap);
	eventFn(buf);
}

/*****************************************************************************/
// Serial bridge

static void bridgeTask(void *)
{
	uint8_t buf[512];
	for (;;) {
		if (sessionActive) {
			vTaskDelay(pdMS_TO_TICKS(5));
			continue;
		}
		size_t n = 0;
		uint32_t first = 0, idle = millis();
		/* Collect bytes for a few ms so the web socket gets bigger chunks. */
		while (n < sizeof buf && !sessionActive) {
			int avail = Serial1.available();
			if (avail > 0) {
				if (n == 0) first = millis();
				n += Serial1.read(buf + n, min((size_t)avail, sizeof buf - n));
			} else if (n > 0 && millis() - first > 15) {
				break;
			} else if (n == 0 && millis() - idle > 20) {
				break;   // nothing to send, go check INT1
			} else {
				vTaskDelay(pdMS_TO_TICKS(2));
			}
		}
		if (n && dataFn) dataFn(buf, n);

		int v = digitalRead(PIN_RP6_INT1);
		if (v != lastInt1) {
			lastInt1 = v;
			event("{\"ev\":\"int1\",\"v\":%d}", v);
		}
	}
}

void begin(Rp6DataFn onData, Rp6EventFn onEvent)
{
	dataFn = onData;
	eventFn = onEvent;
	txLock = xSemaphoreCreateMutex();
	pinMode(PIN_RP6_RESET, OUTPUT);
	digitalWrite(PIN_RP6_RESET, HIGH);
	pinMode(PIN_RP6_INT1, INPUT);
	Serial1.setRxBufferSize(4096);
	Serial1.begin(RP6_BAUD, SERIAL_8N1, PIN_RP6_RX, PIN_RP6_TX);
	xTaskCreatePinnedToCore(bridgeTask, "rp6bridge", 4096, nullptr, 3, nullptr, 1);
}

void write(const uint8_t *data, size_t len)
{
	if (sessionActive) return;
	xSemaphoreTake(txLock, portMAX_DELAY);
	Serial1.write(data, len);
	xSemaphoreGive(txLock);
}

bool busy()
{
	return sessionActive;
}

bool int1()
{
	return digitalRead(PIN_RP6_INT1);
}

void reset(uint16_t holdMs)
{
	digitalWrite(PIN_RP6_RESET, LOW);
	delay(holdMs);
	digitalWrite(PIN_RP6_RESET, HIGH);
}

/*****************************************************************************/
// Low level helpers for bootloader sessions

static void flushInput()
{
	while (Serial1.available()) Serial1.read();
}

static void put(uint8_t b)
{
	Serial1.write(b);
}

static int readByte(uint32_t timeoutMs)
{
	uint32_t t = millis();
	while (millis() - t < timeoutMs) {
		if (Serial1.available()) return Serial1.read();
		vTaskDelay(1);
	}
	return -1;
}

static bool readBytes(uint8_t *out, size_t n, uint32_t timeoutMs)
{
	for (size_t i = 0; i < n; i++) {
		int b = readByte(timeoutMs);
		if (b < 0) return false;
		out[i] = (uint8_t)b;
	}
	return true;
}

/* Wait for one of the given bytes, return it or -1 on timeout. */
static int waitForAny(const uint8_t *set, size_t n, uint32_t timeoutMs)
{
	uint32_t t = millis();
	while (millis() - t < timeoutMs) {
		if (Serial1.available()) {
			uint8_t b = Serial1.read();
			for (size_t i = 0; i < n; i++)
				if (b == set[i]) return b;
		} else {
			vTaskDelay(1);
		}
	}
	return -1;
}

static int waitFor(uint8_t b, uint32_t timeoutMs)
{
	return waitForAny(&b, 1, timeoutMs);
}

static bool waitForText(const char *text, uint32_t timeoutMs)
{
	size_t len = strlen(text), pos = 0;
	uint32_t t = millis();
	while (millis() - t < timeoutMs) {
		if (!Serial1.available()) {
			vTaskDelay(1);
			continue;
		}
		char c = Serial1.read();
		pos = (c == text[pos]) ? pos + 1 : (c == text[0] ? 1 : 0);
		if (pos == len) return true;
	}
	return false;
}

static uint16_t crcUpdate(uint16_t crc, uint8_t data)
{
	data ^= crc & 0xff;
	data ^= data << 4;
	return ((((uint16_t)data << 8) | (crc >> 8)) ^ (uint8_t)(data >> 4) ^ ((uint16_t)data << 3));
}

static void setBaud(uint32_t baud)
{
	Serial1.flush();
	Serial1.updateBaudRate(baud);
}

struct Session {
	Session()
	{
		sessionActive = true;
		vTaskDelay(pdMS_TO_TICKS(30));   // let the bridge task step aside
		setBaud(RP6_BAUD);
		flushInput();
	}
	~Session()
	{
		setBaud(RP6_BAUD);
		flushInput();
		sessionActive = false;
	}
};

static const char *enterBootloader()
{
	event("{\"ev\":\"log\",\"k\":\"log.reset\"}");
	flushInput();
	reset(100);
	if (!waitForText("[RP6BOOT]", 3000)) return "err.noBanner";
	waitFor('\n', 1000);
	vTaskDelay(pdMS_TO_TICKS(25));
	return nullptr;
}

static const char *readId(Rp6Id &id, uint8_t raw[9])
{
	put('H');
	if (!readBytes(raw, 9, 2000)) return "err.noId";
	memcpy(id.tag, raw, 4);
	id.tag[4] = 0;
	for (int i = 0; i < 4; i++)
		if (id.tag[i] < 0x20 || id.tag[i] > 0x7e) id.tag[i] = '?';
	id.boardId = raw[4];
	id.fwMajor = raw[5];
	id.fwMinor = raw[6];
	id.boardRev = raw[7];
	return nullptr;
}

/* Battery voltage of the Robot Base or M32, or negative when unknown. */
static float readBattery(uint8_t boardId)
{
	if (boardId != 1) return -1;
	put(0x95);
	uint8_t raw[2];
	if (!readBytes(raw, 2, 2000)) return -1;
	uint16_t adc = raw[0] | (raw[1] << 8);
	return adc * 10.0f / 1024.0f + 0.1f;
}

static const char *switchHighSpeed(const uint8_t raw[9])
{
	event("{\"ev\":\"log\",\"k\":\"log.highSpeed\"}");
	put('5');
	if (waitFor('F', 2000) < 0) return "err.highSpeed";
	setBaud(RP6_BAUD_HIGH);
	flushInput();
	delay(1);
	const uint8_t sync[] = {0xaa, 0xaa, 0xaa, 0xaa, 0xaa, 0x99};
	Serial1.write(sync, sizeof sync);
	if (waitFor('V', 2000) < 0) return "err.highSpeed";
	Rp6Id again;
	uint8_t raw2[9];
	if (const char *e = readId(again, raw2)) return e;
	if (memcmp(raw, raw2, 8) != 0) return "err.idMismatch";
	return nullptr;
}

/*****************************************************************************/
// Upload

static void uploadTask(void *arg)
{
	Rp6UploadJob *job = (Rp6UploadJob *)arg;
	const char *err = nullptr;
	int failedPage = -1;
	uint32_t started = millis();
	uint16_t imageCrc = 0xffff;
	float voltage = -1;
	Rp6Id id = {};
	{
		Session session;
		uint8_t raw[9];
		uint8_t frame[256 + 7];
		uint32_t pages = job->length / 256;
		bool high = false;

		if (!err) err = enterBootloader();
		if (!err) err = readId(id, raw);
		if (!err && !memEnd(id.boardId)) err = "err.boardNotSupported";
		if (!err && job->start + job->length > memEnd(id.boardId)) err = "err.tooLarge";
		if (!err) {
			voltage = readBattery(id.boardId);
			if (voltage > 0 && voltage <= 5.5f && !job->ignoreLowBattery) err = "err.lowBattery";
		}
		if (!err && job->highSpeed) {
			err = switchHighSpeed(raw);
			high = !err;
		}
		if (!err) {
			put('I');
			if (waitFor('g', 3000) < 0) err = "err.noGo";
			else put('K');
		}
		if (!err) {
			event("{\"ev\":\"log\",\"k\":\"log.uploading\",\"start\":%u,\"end\":%u}",
			      job->start, job->start + job->length);
			for (uint32_t i = 0; i < job->length; i++) imageCrc = crcUpdate(imageCrc, job->data[i]);
		}

		for (uint32_t p = 0; !err && p < pages; p++) {
			uint32_t address = job->start + p * 256;
			const uint8_t *page = job->data + p * 256;
			uint16_t crc = crcUpdate(0xffff, 0xaa);
			frame[0] = 0xaa;
			frame[1] = 0x80;
			frame[2] = 0;                       // no address bits above 64k here
			frame[3] = (address >> 8) & 0xff;
			crc = crcUpdate(crc, frame[1]);
			crc = crcUpdate(crc, frame[2]);
			crc = crcUpdate(crc, frame[3]);
			for (int i = 0; i < 256; i++) {
				frame[4 + i] = page[i];
				crc = crcUpdate(crc, page[i]);
			}
			frame[260] = crc & 0xff;
			frame[261] = crc >> 8;
			frame[262] = 0xaa;

			int retries = 0;
			for (;;) {
				if (waitFor('[', 5000) < 0) { err = "err.timeout"; break; }
				Serial1.write(frame, sizeof frame);
				const uint8_t ack[] = {'B', 'M'};
				int a = waitForAny(ack, 2, 5000);
				if (a < 0) { err = "err.timeout"; break; }
				if (a == 'B') break;
				if (++retries > 5) { err = "err.crc"; break; }
				event("{\"ev\":\"log\",\"k\":\"log.retry\",\"page\":%u,\"retry\":%d}", p, retries);
			}
			if (!err) {
				const uint8_t done[] = {']', 0xd8, 'c'};
				int d = waitForAny(done, 3, 5000);
				if (d < 0) err = "err.timeout";
				else if (d == 0xd8) err = "err.verify";
				else if (d == 'c') err = "err.range";
			}
			if (err) failedPage = p;
			else event("{\"ev\":\"up\",\"p\":%u,\"n\":%u}", p + 1, pages);
		}

		if (!err) {
			if (waitFor('[', 5000) < 0) err = "err.timeout";
			vTaskDelay(pdMS_TO_TICKS(50));
			if (high) setBaud(RP6_BAUD);
			put(0x00);
			Serial1.flush();
		}
		if (!err && job->startAfter) {
			vTaskDelay(pdMS_TO_TICKS(550));
			put('s');
			Serial1.flush();
		}
	}

	if (err) {
		event("{\"ev\":\"upDone\",\"ok\":false,\"err\":\"%s\",\"page\":%d}", err, failedPage);
	} else {
		event("{\"ev\":\"upDone\",\"ok\":true,\"bytes\":%u,\"crc\":\"0x%04X\",\"ms\":%u,\"ub\":%.2f,"
		      "\"name\":\"%s\",\"started\":%s}",
		      job->length, imageCrc, millis() - started, voltage, boardName(id.boardId),
		      job->startAfter ? "true" : "false");
	}
	free(job->data);
	delete job;
	vTaskDelete(nullptr);
}

bool startUpload(const Rp6UploadJob &job)
{
	if (sessionActive) return false;
	Rp6UploadJob *copy = new Rp6UploadJob(job);
	sessionActive = true;   // claim now, the task keeps it
	if (xTaskCreatePinnedToCore(uploadTask, "rp6upload", 6144, copy, 4, nullptr, 1) != pdPASS) {
		sessionActive = false;
		delete copy;
		return false;
	}
	return true;
}

/*****************************************************************************/
// Info

static void infoTask(void *)
{
	const char *err = nullptr;
	Rp6Id id = {};
	float voltage = -1;
	{
		Session session;
		uint8_t raw[9];
		err = enterBootloader();
		if (!err) err = readId(id, raw);
		if (!err) voltage = readBattery(id.boardId);
	}
	if (err) {
		event("{\"ev\":\"info\",\"ok\":false,\"err\":\"%s\"}", err);
	} else {
		event("{\"ev\":\"info\",\"ok\":true,\"tag\":\"%s\",\"board\":%u,\"name\":\"%s\",\"fw\":\"%u.%u\","
		      "\"rev\":%u,\"ub\":%.2f}",
		      id.tag, id.boardId, boardName(id.boardId), id.fwMajor, id.fwMinor, id.boardRev, voltage);
	}
	vTaskDelete(nullptr);
}

bool startInfo()
{
	if (sessionActive) return false;
	sessionActive = true;
	if (xTaskCreatePinnedToCore(infoTask, "rp6info", 4096, nullptr, 4, nullptr, 1) != pdPASS) {
		sessionActive = false;
		return false;
	}
	return true;
}

static void startTask(void *)
{
	bool ok;
	{
		Session session;
		reset(100);
		ok = waitForText("[RP6BOOT]", 3000);
		waitFor('\n', 500);
		vTaskDelay(pdMS_TO_TICKS(25));
		if (ok) {
			put('s');
			Serial1.flush();
		}
	}
	event(ok ? "{\"ev\":\"started\"}" : "{\"ev\":\"log\",\"k\":\"err.noBanner\"}");
	vTaskDelete(nullptr);
}

bool startProgram()
{
	if (sessionActive) return false;
	sessionActive = true;
	if (xTaskCreatePinnedToCore(startTask, "rp6start", 3072, nullptr, 4, nullptr, 1) != pdPASS) {
		sessionActive = false;
		return false;
	}
	return true;
}

}  // namespace rp6
