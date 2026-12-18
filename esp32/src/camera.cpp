/*
 * RP6 WiFi bridge - camera
 * Copyright (c) 2026 Philipp Breitsprecher
 * SPDX-License-Identifier: MIT
 */
#include "camera.h"
#include "config.h"
#include <Preferences.h>
#include <esp_camera.h>
#include <img_converters.h>
#include <Wire.h>
#include <esp_system.h>

namespace cam {

static bool ready;
static Settings cfg = {FRAMESIZE_VGA, 12, false, false, 0};
static Preferences prefs;
static esp_err_t lastError = ESP_OK;
static bool softJpeg;
static framesize_t maxSize = FRAMESIZE_UXGA;
static volatile int inUse;   // frames handed out by grab() and not yet released   // sensor delivers raw frames, the ESP encodes JPEG

static String probeText = "";

/* Survives a software reset: set while the camera starts, cleared once frames
 * arrive. If the ESP crashed in between, the camera is skipped on the next boot
 * so a misbehaving sensor can never lock the bridge in a boot loop. */
static RTC_NOINIT_ATTR uint32_t camGuard;
static RTC_NOINIT_ATTR uint32_t camStage;   // attempt that was running when the guard was armed
static const uint32_t CAM_GUARD_MAGIC = 0xCA3E57A7;
static bool guardArmed;

void confirmRunning()
{
	if (guardArmed) {
		camGuard = 0;
		guardArmed = false;
	}
}

int error()
{
	return lastError;
}

String probe()
{
	return probeText;
}

/* After a failed init: clock the sensor ourselves, scan the SCCB bus and read
 * the id registers of the common sensor families, so we can see what is
 * actually fitted. */
static void probeSensor()
{
	ledcSetup(7, 20000000, 1);
	ledcAttachPin(CAM_PIN_XCLK, 7);
	ledcWrite(7, 1);
	delay(50);
	Wire1.begin(CAM_PIN_SIOD, CAM_PIN_SIOC, 100000);
	auto rd8 = [](uint8_t addr, uint8_t reg) -> int {
		Wire1.beginTransmission(addr);
		Wire1.write(reg);
		if (Wire1.endTransmission(true) != 0) return -1;
		if (Wire1.requestFrom(addr, (uint8_t)1) != 1) return -1;
		return Wire1.read();
	};
	auto rd16 = [](uint8_t addr, uint16_t reg) -> int {
		Wire1.beginTransmission(addr);
		Wire1.write(reg >> 8);
		Wire1.write(reg & 0xff);
		if (Wire1.endTransmission(true) != 0) return -1;
		if (Wire1.requestFrom(addr, (uint8_t)1) != 1) return -1;
		return Wire1.read();
	};
	char buf[96];
	String out;
	for (uint8_t a = 1; a < 127; a++) {
		Wire1.beginTransmission(a);
		if (Wire1.endTransmission() != 0) continue;
		/* OV2640 needs the sensor register bank selected first. */
		Wire1.beginTransmission(a);
		Wire1.write(0xff);
		Wire1.write(0x01);
		Wire1.endTransmission();
		snprintf(buf, sizeof buf, "0x%02X: 0A/0B=%02X%02X F0/F1=%02X%02X 300A/B=%02X%02X; ", a,
		         rd8(a, 0x0a) & 0xff, rd8(a, 0x0b) & 0xff, rd8(a, 0xf0) & 0xff, rd8(a, 0xf1) & 0xff,
		         rd16(a, 0x300a) & 0xff, rd16(a, 0x300b) & 0xff);
		out += buf;
	}
	Wire1.end();
	ledcDetachPin(CAM_PIN_XCLK);
	probeText = out.length() ? out : String("no device on SCCB");
	log_w("camera probe: %s", probeText.c_str());
}

static void apply()
{
	sensor_t *s = esp_camera_sensor_get();
	if (!s) return;
	s->set_framesize(s, (framesize_t)cfg.frameSize);
	s->set_quality(s, cfg.quality);
	s->set_vflip(s, cfg.vflip);
	s->set_hmirror(s, cfg.hmirror);
	s->set_brightness(s, cfg.brightness);
}

bool begin()
{
	esp_reset_reason_t why = esp_reset_reason();
	bool crashed = why == ESP_RST_PANIC || why == ESP_RST_INT_WDT || why == ESP_RST_TASK_WDT || why == ESP_RST_WDT;
	/* A setup that crashed the ESP is skipped from now on (stored in NVS). */
	uint8_t firstStage = 0;
	{
		Preferences p;
		p.begin("cam", false);
		firstStage = p.getUChar("start", 0);
		if (camGuard == CAM_GUARD_MAGIC && crashed && camStage + 1 > firstStage) {
			firstStage = camStage + 1;
			p.putUChar("start", firstStage);
			log_e("camera crashed with setup %u, using the next one", camStage);
		}
		p.end();
	}
	camGuard = 0;

	prefs.begin("cam", false);
	cfg.frameSize = prefs.getUChar("fs", FRAMESIZE_VGA);
	cfg.quality = prefs.getUChar("q", 12);
	cfg.vflip = prefs.getBool("vf", false);
	cfg.hmirror = prefs.getBool("hm", false);
	cfg.brightness = prefs.getChar("br", 0);

	/* Try the full setup first, then gentler ones: lower clock, fewer buffers. */
	/* Sensors without a JPEG engine (GC0308, GC032A, OV7670, OV7725 on 0x21)
	 * answer 0x106 for JPEG: those run in RGB565 and the ESP encodes. */
	struct Attempt { int xclk; framesize_t size; int fbs; camera_fb_location_t where; pixformat_t fmt; };
	const Attempt attempts[] = {
		{20000000, FRAMESIZE_UXGA, 2, CAMERA_FB_IN_PSRAM, PIXFORMAT_JPEG},
		{10000000, FRAMESIZE_SVGA, 1, CAMERA_FB_IN_PSRAM, PIXFORMAT_JPEG},
		{10000000, FRAMESIZE_VGA, 2, CAMERA_FB_IN_PSRAM, PIXFORMAT_RGB565},
		{20000000, FRAMESIZE_QVGA, 2, CAMERA_FB_IN_PSRAM, PIXFORMAT_RGB565},
		{10000000, FRAMESIZE_QVGA, 1, CAMERA_FB_IN_PSRAM, PIXFORMAT_RGB565},
		{10000000, FRAMESIZE_VGA, 1, CAMERA_FB_IN_DRAM, PIXFORMAT_JPEG},
	};
	esp_err_t err = ESP_FAIL;
	const uint8_t count = sizeof attempts / sizeof attempts[0];
	if (firstStage >= count) {
		lastError = ESP_ERR_INVALID_STATE;
		probeText = "every camera setup crashed, camera disabled";
		return false;
	}
	for (uint8_t stage = firstStage; stage < count; stage++) {
		const Attempt &a = attempts[stage];
		if (a.where == CAMERA_FB_IN_PSRAM && !psramFound()) continue;
		camStage = stage;
		camGuard = CAM_GUARD_MAGIC;   // armed until frames have run for a while
		guardArmed = true;
		camera_config_t c = {};
		c.ledc_channel = LEDC_CHANNEL_0;
		c.ledc_timer = LEDC_TIMER_0;
		c.pin_d0 = CAM_PIN_D0;
		c.pin_d1 = CAM_PIN_D1;
		c.pin_d2 = CAM_PIN_D2;
		c.pin_d3 = CAM_PIN_D3;
		c.pin_d4 = CAM_PIN_D4;
		c.pin_d5 = CAM_PIN_D5;
		c.pin_d6 = CAM_PIN_D6;
		c.pin_d7 = CAM_PIN_D7;
		c.pin_xclk = CAM_PIN_XCLK;
		c.pin_pclk = CAM_PIN_PCLK;
		c.pin_vsync = CAM_PIN_VSYNC;
		c.pin_href = CAM_PIN_HREF;
		c.pin_sccb_sda = CAM_PIN_SIOD;
		c.pin_sccb_scl = CAM_PIN_SIOC;
		c.pin_pwdn = CAM_PIN_PWDN;
		c.pin_reset = CAM_PIN_RESET;
		c.xclk_freq_hz = a.xclk;
		c.pixel_format = a.fmt;
		c.frame_size = a.size;
		c.jpeg_quality = 12;
		c.fb_count = a.fbs;
		c.fb_location = a.where;
		c.grab_mode = a.fbs > 1 ? CAMERA_GRAB_LATEST : CAMERA_GRAB_WHEN_EMPTY;
		err = esp_camera_init(&c);
		lastError = err;
		if (err == ESP_OK) {
			softJpeg = a.fmt != PIXFORMAT_JPEG;
			maxSize = a.size;
			break;
		}
		camGuard = 0;
		guardArmed = false;
		log_e("camera init failed: 0x%x (xclk %d, fb %d)", err, a.xclk, a.fbs);
		esp_camera_deinit();
		delay(100);
	}
	if (err != ESP_OK) {
		ready = false;
		camGuard = 0;
		guardArmed = false;
		probeSensor();
		return false;
	}
	if (cfg.frameSize > maxSize) cfg.frameSize = maxSize;
	ready = true;
	apply();
	return true;
}

bool ok()
{
	return ready;
}

const char *sensorName()
{
	if (!ready) return "none";
	sensor_t *s = esp_camera_sensor_get();
	switch (s->id.PID) {
	case OV2640_PID: return "OV2640";
	case OV3660_PID: return "OV3660";
	case OV5640_PID: return "OV5640";
	case OV7670_PID: return "OV7670";
	case OV7725_PID: return "OV7725";
	case GC0308_PID: return "GC0308";
	case GC032A_PID: return "GC032A";
	case GC2145_PID: return "GC2145";
	case BF3005_PID: return "BF3005";
	case BF20A6_PID: return "BF20A6";
	default: return "unknown";
	}
}

bool softwareJpeg()
{
	return softJpeg;
}

int maxFrameSize()
{
	return maxSize;
}

bool grab(Frame &f)
{
	f = {};
	if (!ready) return false;
	inUse++;
	f.fb = esp_camera_fb_get();
	if (!f.fb) {
		inUse--;
		return false;
	}
	if (f.fb->format == PIXFORMAT_JPEG) {
		f.buf = f.fb->buf;
		f.len = f.fb->len;
		return true;
	}
	/* Map the 4..63 "lower is better" scale to the encoder's 1..100. */
	uint8_t q = constrain(100 - cfg.quality * 3 / 2, 30, 95);
	if (!frame2jpg(f.fb, q, &f.buf, &f.len)) {
		esp_camera_fb_return(f.fb);
		f.fb = nullptr;
		inUse--;
		return false;
	}
	f.own = true;
	esp_camera_fb_return(f.fb);   // raw frame no longer needed
	f.fb = nullptr;
	return true;
}

void release(Frame &f)
{
	if (!f.buf && !f.fb) return;
	if (f.own) free(f.buf);
	if (f.fb) esp_camera_fb_return(f.fb);
	f = {};
	inUse--;
}

/* Flash writes (OTA) suspend the PSRAM cache, and a running camera then
 * crashes the ESP: stop it completely before updating. */
void stop()
{
	if (!ready) return;
	ready = false;
	uint32_t t = millis();
	while (inUse > 0 && millis() - t < 3000) delay(10);
	delay(100);
	esp_camera_deinit();
	confirmRunning();
	log_i("camera stopped for the update");
}

Settings get()
{
	return cfg;
}

bool set(const char *key, int value)
{
	if (!strcmp(key, "framesize")) {
		if (value < 0 || value > FRAMESIZE_UXGA) return false;
		if (value > maxSize) value = maxSize;
		cfg.frameSize = value;
		prefs.putUChar("fs", value);
	} else if (!strcmp(key, "quality")) {
		cfg.quality = constrain(value, 4, 63);
		prefs.putUChar("q", cfg.quality);
	} else if (!strcmp(key, "vflip")) {
		cfg.vflip = value != 0;
		prefs.putBool("vf", cfg.vflip);
	} else if (!strcmp(key, "hmirror")) {
		cfg.hmirror = value != 0;
		prefs.putBool("hm", cfg.hmirror);
	} else if (!strcmp(key, "brightness")) {
		cfg.brightness = constrain(value, -2, 2);
		prefs.putChar("br", cfg.brightness);
	} else {
		return false;
	}
	apply();
	return true;
}

}  // namespace cam
