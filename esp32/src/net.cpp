/*
 * RP6 WiFi bridge - WiFi, access point fallback, mDNS
 * Copyright (c) 2026 Philipp Breitsprecher
 * SPDX-License-Identifier: MIT
 *
 * With a stored network the bridge joins it as a station. When that does not
 * work within 15 s (or nothing is stored), it opens its own access point
 * "RP6-xxxx" with a captive portal and keeps trying the stored network in the
 * background. Once the station is connected, the access point closes again.
 */
#include "net.h"
#include "config.h"
#include <DNSServer.h>
#include <ESPmDNS.h>
#include <Preferences.h>
#include <WiFi.h>

namespace net {

static Preferences prefs;
static DNSServer dns;
static String ssid, pass, apName;
static bool ap;
static uint32_t lastAttempt, connectedSince;

static void startAp()
{
	if (ap) return;
	WiFi.mode(WIFI_AP_STA);
	WiFi.softAP(apName.c_str(), AP_PASSWORD);
	dns.start(53, "*", WiFi.softAPIP());
	ap = true;
	log_i("AP %s started at %s", apName.c_str(), WiFi.softAPIP().toString().c_str());
}

static void stopAp()
{
	if (!ap) return;
	dns.stop();
	WiFi.softAPdisconnect(true);
	WiFi.mode(WIFI_STA);
	ap = false;
}

static void connectSta()
{
	lastAttempt = millis();
	if (ssid.length()) WiFi.begin(ssid.c_str(), pass.c_str());
}

void begin()
{
	prefs.begin("wifi", false);
	ssid = prefs.getString("ssid", "");
	pass = prefs.getString("pass", "");
	char suffix[8];
	snprintf(suffix, sizeof suffix, "%04X", (uint16_t)(ESP.getEfuseMac() >> 32));
	apName = String(AP_SSID_PREFIX) + suffix;

	WiFi.persistent(false);
	WiFi.setHostname(HOSTNAME);
	WiFi.mode(WIFI_STA);
	WiFi.setSleep(false);   // lower latency for driving and the camera
	if (ssid.length()) {
		connectSta();
		uint32_t t = millis();
		while (WiFi.status() != WL_CONNECTED && millis() - t < 15000) delay(100);
	}
	if (WiFi.status() != WL_CONNECTED) startAp();
	else connectedSince = millis();

	MDNS.begin(HOSTNAME);
	MDNS.addService("http", "tcp", 80);
}

void loop()
{
	if (ap) dns.processNextRequest();
	bool up = WiFi.status() == WL_CONNECTED;
	if (up) {
		if (!connectedSince) connectedSince = millis();
		/* Leave the AP open a little so a phone on it can follow the switch. */
		if (ap && millis() - connectedSince > 30000 && WiFi.softAPgetStationNum() == 0) stopAp();
	} else {
		connectedSince = 0;
		if (!ap && millis() - lastAttempt > 20000) startAp();
		if (ssid.length() && millis() - lastAttempt > 30000) connectSta();
	}
}

bool apActive()
{
	return ap;
}

bool staConnected()
{
	return WiFi.status() == WL_CONNECTED;
}

String apSsid()
{
	return apName;
}

String staSsid()
{
	return ssid;
}

String ip()
{
	return staConnected() ? WiFi.localIP().toString() : WiFi.softAPIP().toString();
}

int rssi()
{
	return staConnected() ? WiFi.RSSI() : 0;
}

void setCredentials(const String &newSsid, const String &newPass)
{
	ssid = newSsid;
	pass = newPass;
	prefs.putString("ssid", ssid);
	prefs.putString("pass", pass);
	WiFi.disconnect(false);
	if (!ap) startAp();   // keep the page reachable while switching
	connectSta();
}

static void jsonEscape(String &out, const String &s)
{
	for (char c : s) {
		if (c == '"' || c == '\\') out += '\\';
		if ((uint8_t)c < 0x20) continue;
		out += c;
	}
}

String scanJson()
{
	int n = WiFi.scanNetworks(false, false);
	String out = "[";
	for (int i = 0; i < n; i++) {
		if (i) out += ',';
		out += "{\"ssid\":\"";
		jsonEscape(out, WiFi.SSID(i));
		out += "\",\"rssi\":" + String(WiFi.RSSI(i));
		out += ",\"open\":" + String(WiFi.encryptionType(i) == WIFI_AUTH_OPEN ? "true" : "false") + "}";
	}
	out += "]";
	WiFi.scanDelete();
	return out;
}

}  // namespace net
