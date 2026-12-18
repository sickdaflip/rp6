/*
 * RP6 LightHunter - finds the brightest spot in the room
 * Copyright (c) 2026 Philipp Breitsprecher
 * SPDX-License-Identifier: MIT
 *
 * Works with the standard RP6 Robot Base hardware: the two light sensors
 * (LDRs) at the front, ACS, bumpers and wheel encoders.
 *
 * How it searches
 *   1. SCAN      turn on the spot in 12 steps of 30 degrees and measure the
 *                light in every direction (averaged over several samples)
 *   2. TURN      face the brightest direction (heading from odometry)
 *   3. APPROACH  drive towards the light and steer with the left/right
 *                difference; remember the brightest point passed so far
 *   4. REVERSE   if the light falls clearly below that peak, the robot has
 *                passed the brightest point: back up to it and scan again
 *   5. ARRIVED   when two scans in a row bring no noticeable improvement,
 *                the brightest reachable spot is found. The robot stops and
 *                waits; if the light changes a lot, it starts again.
 *
 * Protection
 *   - Bumpers: back off, turn away, scan again
 *   - ACS: turn away from obstacles, drive past them, scan again
 *   - Battery below 5.9 V, blocked motors or too much motor current: stop
 *
 * Start with a short bumper press, the shell command "start" or the
 * "seek" button in the web loader dashboard. Stop with "stop".
 *
 * Serial: 38400 baud, commands end with \n. Telemetry lines start with "@"
 * (JSON, same format as RP6 OVERDRIVE), events with "!".
 */

#include "RP6RobotBaseLib.h"
#include <math.h>
#include <string.h>
#include <stdlib.h>
#include <avr/pgmspace.h>

/*****************************************************************************/
// Configuration

#define MM_PER_COUNT        0.24f
#define TRACK_WIDTH_MM      189.2f
#define SCAN_STEPS          12          // 12 x 30 degrees
#define SCAN_STEP_DEG       30
#define SCAN_SPEED          45
#define ESCAPE_SPEED        60
#define SETTLE_MS           250         // let the motors stop before measuring
#define SAMPLE_MS           200         // average the light over this time
#define APPROACH_SPEED_DEF  60
#define APPROACH_MAX_MS     5000        // re-aim at least this often
#define PEAK_DROP_PERCENT   15          // passed the peak when this much darker
#define IMPROVE_MIN         12          // smallest improvement that counts
#define NO_IMPROVE_LIMIT    2
#define RESTART_CHANGE_PCT  30          // restart when the light changes this much
#define BAT_LOW_MV          5900
#define BAT_LOW_TIME_MS     3000
#define STALL_TIME_MS       700
#define OVERCURRENT_ADC     600
#define OVERCURRENT_TIME_MS 400

/*****************************************************************************/
// Non-blocking transmit queue (same idea as in RP6 OVERDRIVE)

#define TX_SIZE 256
static char txBuf[TX_SIZE];
static volatile uint8_t txHead, txTail;

static void txPump(void)
{
	if (txHead != txTail && (UCSRA & (1 << UDRE))) {
		UDR = txBuf[txTail];
		txTail++;
	}
}

static void txPut(char c)
{
	uint8_t next = (uint8_t)(txHead + 1);
	while (next == txTail) txPump();
	txBuf[txHead] = c;
	txHead = next;
}

static uint8_t txFree(void)
{
	return (uint8_t)(txTail - txHead - 1);
}

static void txStrP(const char *s)
{
	char c;
	while ((c = pgm_read_byte(s++))) txPut(c);
}
#define TXP(__s) txStrP(PSTR(__s))

static void txInt(int32_t v)
{
	char buf[12];
	ltoa(v, buf, 10);
	for (char *p = buf; *p; p++) txPut(*p);
}

static void jsonInt(const char *key, int32_t v)
{
	txPut('"');
	txStrP(key);
	TXP("\":");
	txInt(v);
	txPut(',');
}

static void jsonStr(const char *key, const char *valueP)
{
	txPut('"');
	txStrP(key);
	TXP("\":\"");
	txStrP(valueP);
	TXP("\",");
}

/*****************************************************************************/
// Odometry

static float odoX, odoY, odoH;
static uint16_t prevDistL, prevDistR;

static void odometryUpdate(void)
{
	uint16_t l, r;
	cli();
	l = getLeftDistance();
	r = getRightDistance();
	sei();
	int16_t dl = (int16_t)(l - prevDistL);
	int16_t dr = (int16_t)(r - prevDistR);
	prevDistL = l;
	prevDistR = r;
	if (dl < 0) dl = 0;
	if (dr < 0) dr = 0;
	if (getLeftDir() == BWD) dl = -dl;
	if (getRightDir() == BWD) dr = -dr;
	if (dl == 0 && dr == 0) return;
	float sl = dl * MM_PER_COUNT, sr = dr * MM_PER_COUNT;
	float ds = (sl + sr) * 0.5f;
	float dh = (sr - sl) / TRACK_WIDTH_MM;
	float mid = odoH + dh * 0.5f;
	odoX += ds * cosf(mid);
	odoY += ds * sinf(mid);
	odoH += dh;
	if (odoH > (float)M_PI) odoH -= 2.0f * (float)M_PI;
	if (odoH < -(float)M_PI) odoH += 2.0f * (float)M_PI;
}

static float wrapAngle(float a)
{
	while (a > (float)M_PI) a -= 2.0f * (float)M_PI;
	while (a < -(float)M_PI) a += 2.0f * (float)M_PI;
	return a;
}

/* move() and rotate() reset the distance counters of the library. */
static void startRotate(uint8_t speed, uint8_t dir, uint16_t deg)
{
	odometryUpdate();
	rotate(speed, dir, deg, false);
	prevDistL = prevDistR = 0;
}

static void startMove(uint8_t speed, uint8_t dir, uint16_t mm)
{
	odometryUpdate();
	move(speed, dir, DIST_MM(mm), false);
	prevDistL = prevDistR = 0;
}

/*****************************************************************************/
// State machine

enum {
	S_IDLE, S_SCAN, S_TURN, S_APPROACH, S_REVERSE,
	S_ESCAPE, S_AVOID, S_ARRIVED, S_SAFETY
};

static const char st0[] PROGMEM = "idle";
static const char st1[] PROGMEM = "scan";
static const char st2[] PROGMEM = "turn";
static const char st3[] PROGMEM = "approach";
static const char st4[] PROGMEM = "reverse";
static const char st5[] PROGMEM = "escape";
static const char st6[] PROGMEM = "avoid";
static const char st7[] PROGMEM = "arrived";
static const char st8[] PROGMEM = "safety";
static const char * const stateNames[] PROGMEM = {st0, st1, st2, st3, st4, st5, st6, st7, st8};

static uint8_t state = S_IDLE;
static uint8_t sub;                 // sub step inside a state
static uint8_t cruiseSpeed = APPROACH_SPEED_DEF;

static uint16_t light;              // left + right, 0..2046
static uint16_t lightL, lightR;

// scan results
static uint8_t scanIdx;
static uint32_t sampleSum;
static uint16_t sampleCount;
static uint16_t scanValue[SCAN_STEPS];
static float scanHeading[SCAN_STEPS];
static uint16_t scanBest, prevScanBest;
static uint8_t noImprove;
static uint8_t scanCount;

// approach
static uint16_t peak;
static float peakX, peakY;
static uint16_t arrivedLight;

// escape / avoid
static uint8_t escapeDir;

static uint16_t batteryMv;
static uint8_t safetyReason;
static uint16_t lowBatMs, stallMs, currentMs;

static const char sf0[] PROGMEM = "";
static const char sf1[] PROGMEM = "battery";
static const char sf2[] PROGMEM = "stall";
static const char sf3[] PROGMEM = "current";
static const char * const safetyNames[] PROGMEM = {sf0, sf1, sf2, sf3};

static void setState(uint8_t s)
{
	state = s;
	sub = 0;
	if (s == S_SCAN) scanIdx = 0;
	setStopwatch2(0);
	TXP("!state ");
	txStrP((const char *)pgm_read_word(&stateNames[s]));
	txPut('\n');
}

static void driveStop(void)
{
	moveAtSpeed(0, 0);
}

static void driveCurve(int16_t left, int16_t right)
{
	if (left < 0) left = 0;
	if (right < 0) right = 0;
	if (left > 160) left = 160;
	if (right > 160) right = 160;
	changeDirection(FWD);
	moveAtSpeed((uint8_t)left, (uint8_t)right);
}

static void startSearch(void)
{
	safetyReason = 0;
	lowBatMs = stallMs = currentMs = 0;
	prevScanBest = 0;
	noImprove = 0;
	scanCount = 0;
	setState(S_SCAN);
}

static void stopSearch(void)
{
	stop();
	setState(S_IDLE);
}

/* Rotate on the spot by a signed angle in radians (positive = left). */
static void rotateBy(float angle)
{
	int16_t deg = (int16_t)lroundf(angle * 180.0f / (float)M_PI);
	if (deg == 0) return;
	startRotate(SCAN_SPEED, deg > 0 ? LEFT : RIGHT, (uint16_t)abs(deg));
}

/*****************************************************************************/
// SCAN: measure the light in 12 directions

static void doScan(void)
{
	switch (sub) {
	case 0: // start of a step: wait until standing still
		if (!isMovementComplete()) return;
		driveStop();
		setStopwatch2(0);
		sub = 1;
		break;
	case 1: // settle
		if (getStopwatch2() < SETTLE_MS) return;
		sampleSum = 0;
		sampleCount = 0;
		setStopwatch2(0);
		sub = 2;
		break;
	case 2: // sample
		sampleSum += light;
		sampleCount++;
		if (getStopwatch2() < SAMPLE_MS) return;
		odometryUpdate();
		scanValue[scanIdx] = (uint16_t)(sampleSum / sampleCount);
		scanHeading[scanIdx] = odoH;
		scanIdx++;
		if (scanIdx < SCAN_STEPS) {
			startRotate(SCAN_SPEED, LEFT, SCAN_STEP_DEG);
			sub = 0;
			return;
		}
		sub = 3;
		break;
	case 3: { // evaluate
		uint8_t best = 0;
		uint32_t total = 0;
		for (uint8_t i = 0; i < SCAN_STEPS; i++) {
			total += scanValue[i];
			if (scanValue[i] > scanValue[best]) best = i;
		}
		scanBest = scanValue[best];
		scanCount++;
		TXP("!scan best ");
		txInt(scanBest);
		TXP(" at ");
		txInt(lroundf(scanHeading[best] * 180.0f / (float)M_PI));
		TXP(" deg, mean ");
		txInt((int32_t)(total / SCAN_STEPS));
		txPut('\n');

		uint16_t needed = prevScanBest / 20;
		if (needed < IMPROVE_MIN) needed = IMPROVE_MIN;
		if (scanCount > 1 && scanBest < prevScanBest + needed) noImprove++;
		else noImprove = 0;
		if (scanBest > prevScanBest) prevScanBest = scanBest;

		if (noImprove >= NO_IMPROVE_LIMIT) {
			/* Face the best direction once more, then rest there. */
			rotateBy(wrapAngle(scanHeading[best] - odoH));
			arrivedLight = 0;
			setState(S_ARRIVED);
			return;
		}
		rotateBy(wrapAngle(scanHeading[best] - odoH));
		setState(S_TURN);
		break;
	}
	}
}

/*****************************************************************************/
// TURN, APPROACH, REVERSE

static void doTurn(void)
{
	if (!isMovementComplete()) return;
	peak = light;
	odometryUpdate();
	peakX = odoX;
	peakY = odoY;
	setState(S_APPROACH);
}

static void doApproach(void)
{
	odometryUpdate();
	if (light > peak) {
		peak = light;
		peakX = odoX;
		peakY = odoY;
	}
	float back = hypotf(odoX - peakX, odoY - peakY);
	uint16_t limit = (uint16_t)((uint32_t)peak * (100 - PEAK_DROP_PERCENT) / 100);
	if (light < limit && back > 60.0f) {
		/* Passed the brightest point: go back to it. */
		stop();
		TXP("!peak passed\n");
		if (back > 400.0f) back = 400.0f;
		startMove(cruiseSpeed, BWD, (uint16_t)back);
		setState(S_REVERSE);
		return;
	}
	if (getStopwatch2() > APPROACH_MAX_MS) {
		stop();
		setState(S_SCAN);
		return;
	}
	int16_t diff = (int16_t)lightL - (int16_t)lightR;
	int16_t steer = diff / 4;
	if (steer > 30) steer = 30;
	if (steer < -30) steer = -30;
	driveCurve(cruiseSpeed - steer, cruiseSpeed + steer);
}

static void doReverse(void)
{
	if (isMovementComplete()) setState(S_SCAN);
}

/*****************************************************************************/
// Protection: bumpers, ACS, battery, motors

static void bumpersChanged(void)
{
	if (!(bumper_left || bumper_right)) return;
	if (state == S_IDLE) {
		startSearch();
		return;
	}
	if (state == S_SAFETY) return;
	TXP("!bumper\n");
	escapeDir = bumper_left && !bumper_right ? RIGHT
	          : bumper_right && !bumper_left ? LEFT
	          : (TCNT0 & 1) ? LEFT : RIGHT;
	stop();
	startMove(ESCAPE_SPEED, BWD, 120);
	setState(S_ESCAPE);
}

static void doEscape(void)
{
	if (!isMovementComplete()) return;
	if (sub == 0) {
		startRotate(SCAN_SPEED, escapeDir, 70);
		sub = 1;
		return;
	}
	setState(S_SCAN);
}

static void doAvoid(void)
{
	if (!isMovementComplete()) return;
	if (sub == 0) {
		/* Turned away, now drive a bit past the obstacle. */
		if (obstacle_left || obstacle_right) {
			startRotate(SCAN_SPEED, escapeDir, 30);
			return;
		}
		startMove(cruiseSpeed, FWD, 150);
		sub = 1;
		return;
	}
	setState(S_SCAN);
}

static void checkObstacles(void)
{
	if (state != S_APPROACH && !(state == S_AVOID && sub == 1)) return;
	if (!(obstacle_left || obstacle_right)) return;
	/* Something right in front of the light: rescan from here instead. */
	TXP("!obstacle\n");
	stop();
	escapeDir = obstacle_left && !obstacle_right ? RIGHT
	          : obstacle_right && !obstacle_left ? LEFT
	          : (TCNT0 & 1) ? LEFT : RIGHT;
	startRotate(SCAN_SPEED, escapeDir, obstacle_left && obstacle_right ? 90 : 45);
	setState(S_AVOID);
}

static void triggerSafety(uint8_t reason)
{
	if (state == S_SAFETY) return;
	safetyReason = reason;
	stop();
	TXP("!safety ");
	txStrP((const char *)pgm_read_word(&safetyNames[reason]));
	txPut('\n');
	setState(S_SAFETY);
}

/* Every 50 ms. */
static void checkSafety(void)
{
	batteryMv = (uint16_t)(((uint32_t)adcBat * 10000UL) / 1024UL + 100UL);
	lowBatMs = batteryMv < BAT_LOW_MV ? lowBatMs + 50 : 0;
	if (lowBatMs > BAT_LOW_TIME_MS) triggerSafety(1);

	uint8_t pushing = (getDesSpeedLeft() > 20 && getLeftSpeed() < 3 && mleft_power > 150)
			|| (getDesSpeedRight() > 20 && getRightSpeed() < 3 && mright_power > 150);
	stallMs = pushing ? stallMs + 50 : 0;
	if (stallMs > STALL_TIME_MS) triggerSafety(2);

	uint8_t hot = adcMotorCurrentLeft > OVERCURRENT_ADC || adcMotorCurrentRight > OVERCURRENT_ADC;
	currentMs = hot ? currentMs + 50 : 0;
	if (currentMs > OVERCURRENT_TIME_MS) triggerSafety(3);
}

/*****************************************************************************/
// ARRIVED: wait and watch the light

static void doArrived(void)
{
	if (!isMovementComplete()) return;
	if (arrivedLight == 0) {
		driveStop();
		arrivedLight = light ? light : 1;
		TXP("!arrived light ");
		txInt(arrivedLight);
		txPut('\n');
		return;
	}
	/* Someone moved the lamp or opened the curtains? */
	uint16_t delta = light > arrivedLight ? light - arrivedLight : arrivedLight - light;
	if (getStopwatch2() > 3000 && (uint32_t)delta * 100 > (uint32_t)arrivedLight * RESTART_CHANGE_PCT) {
		TXP("!light changed\n");
		startSearch();
	}
}

/*****************************************************************************/
// LEDs every 100 ms

static void updateLeds(void)
{
	static uint8_t frame;
	frame++;
	uint8_t leds = 0;
	switch (state) {
	case S_IDLE:     leds = (frame & 8) ? 0b001001 : 0; break;
	case S_SCAN: {
		/* One LED runs around while scanning. */
		static const uint8_t ring[] PROGMEM = {0b000001, 0b000010, 0b000100, 0b100000, 0b010000, 0b001000};
		leds = pgm_read_byte(&ring[scanIdx % 6]);
		break;
	}
	case S_TURN:     leds = 0b010010; break;
	case S_APPROACH: leds = lightL > lightR ? 0b111000 : 0b000111; break;
	case S_REVERSE:  leds = (frame & 1) ? 0b001001 : 0; break;
	case S_ESCAPE:
	case S_AVOID:    leds = (frame & 1) ? 0b100100 : 0b011011; break;
	case S_ARRIVED:  leds = (frame & 4) ? 0b111111 : 0b000000; break;
	case S_SAFETY:   leds = (frame & 2) ? 0b111111 : 0; break;
	}
	setLEDs(leds);
}

/*****************************************************************************/
// Telemetry in the RP6 OVERDRIVE format, so the dashboard can show it

static uint16_t teleInterval = 250;
static uint32_t uptimeMs;

static void emitTelemetry(void)
{
	if (txFree() < 220) return;
	txPut('@');
	txPut('{');
	jsonInt(PSTR("t"), (int32_t)uptimeMs);
	jsonStr(PSTR("m"), state == S_IDLE || state == S_SAFETY ? PSTR("idle") : PSTR("seek"));
	jsonStr(PSTR("b"), (const char *)pgm_read_word(&stateNames[state]));
	jsonInt(PSTR("x"), lroundf(odoX));
	jsonInt(PSTR("y"), lroundf(odoY));
	jsonInt(PSTR("h"), lroundf(odoH * 180.0f / (float)M_PI));
	jsonInt(PSTR("vl"), getLeftSpeed());
	jsonInt(PSTR("vr"), getRightSpeed());
	jsonInt(PSTR("sl"), getDesSpeedLeft());
	jsonInt(PSTR("sr"), getDesSpeedRight());
	jsonInt(PSTR("pl"), mleft_power);
	jsonInt(PSTR("pr"), mright_power);
	jsonInt(PSTR("il"), adcMotorCurrentLeft);
	jsonInt(PSTR("ir"), adcMotorCurrentRight);
	jsonInt(PSTR("ub"), batteryMv);
	jsonInt(PSTR("ll"), lightL);
	jsonInt(PSTR("lr"), lightR);
	jsonInt(PSTR("bl"), bumper_left ? 1 : 0);
	jsonInt(PSTR("br"), bumper_right ? 1 : 0);
	jsonInt(PSTR("ol"), obstacle_left ? 1 : 0);
	jsonInt(PSTR("or"), obstacle_right ? 1 : 0);
	jsonInt(PSTR("cs"), cruiseSpeed);
	jsonInt(PSTR("pk"), peak);
	jsonInt(PSTR("sb"), scanBest);
	jsonStr(PSTR("sf"), (const char *)pgm_read_word(&safetyNames[safetyReason]));
	jsonStr(PSTR("ml"), PSTR("idle,seek"));
	TXP("\"v\":1}\n");
}

/*****************************************************************************/
// Shell

#define LINE_MAX 32
static char line[LINE_MAX];
static uint8_t lineLen;

static void shellExecute(void)
{
	char *cmd = strtok(line, " ");
	char *arg = strtok(NULL, " ");
	if (!cmd) return;
	if (strcmp_P(cmd, PSTR("help")) == 0 || strcmp_P(cmd, PSTR("?")) == 0) {
		TXP("RP6 LightHunter commands:\n"
		    "  start | stop | status | speed <30..120> | tele <ms|off> | zero\n"
		    "  mode <idle|seek> (used by the web loader dashboard)\n"
		    "A short bumper press also starts the search.\n");
	} else if (strcmp_P(cmd, PSTR("start")) == 0
			|| (strcmp_P(cmd, PSTR("mode")) == 0 && arg && strcmp_P(arg, PSTR("idle")) != 0)) {
		startSearch();
	} else if (strcmp_P(cmd, PSTR("stop")) == 0
			|| (strcmp_P(cmd, PSTR("mode")) == 0 && arg && strcmp_P(arg, PSTR("idle")) == 0)) {
		stopSearch();
	} else if (strcmp_P(cmd, PSTR("status")) == 0) {
		TXP("state ");
		txStrP((const char *)pgm_read_word(&stateNames[state]));
		TXP(", light ");
		txInt(light);
		TXP(" (L ");
		txInt(lightL);
		TXP(", R ");
		txInt(lightR);
		TXP("), best scan ");
		txInt(prevScanBest);
		TXP(", scans ");
		txInt(scanCount);
		TXP(", battery ");
		txInt(batteryMv);
		TXP(" mV\n");
	} else if (strcmp_P(cmd, PSTR("speed")) == 0 && arg) {
		int16_t v = atoi(arg);
		if (v < 30) v = 30;
		if (v > 120) v = 120;
		cruiseSpeed = (uint8_t)v;
		TXP("!speed\n");
	} else if (strcmp_P(cmd, PSTR("tele")) == 0 && arg) {
		teleInterval = strcmp_P(arg, PSTR("off")) == 0 ? 0 : (uint16_t)atoi(arg);
		if (teleInterval && teleInterval < 100) teleInterval = 100;
	} else if (strcmp_P(cmd, PSTR("zero")) == 0) {
		odometryUpdate();
		odoX = odoY = odoH = 0;
		TXP("!zero\n");
	} else {
		TXP("?unknown command, try help\n");
	}
}

static void shellPoll(void)
{
	while (getBufferLength()) {
		char c = readChar();
		if (c == '\r') continue;
		if (c == '\n') {
			line[lineLen] = 0;
			if (lineLen) shellExecute();
			lineLen = 0;
		} else if (lineLen < LINE_MAX - 1) {
			line[lineLen++] = c;
		}
	}
}

/*****************************************************************************/
// Main

int main(void)
{
	initRobotBase();
	setLEDs(0b111111);
	mSleep(300);
	setLEDs(0);

	BUMPERS_setStateChangedHandler(bumpersChanged);
	powerON();
	setACSPwrMed();

	TXP("\nRP6 LightHunter - finds the brightest spot in the room.\n"
	    "Press a bumper or type \"start\" to begin, \"help\" for commands.\n");
	setState(S_IDLE);

	startStopwatch1();   // 10 ms tick
	startStopwatch2();   // state timer
	startStopwatch4();   // telemetry
	uint8_t tick = 0;

	for (;;) {
		task_RP6System();
		txPump();
		shellPoll();

		if (getStopwatch1() >= 10) {
			uptimeMs += getStopwatch1();
			setStopwatch1(0);
			tick++;

			odometryUpdate();
			lightL = adcLSL;
			lightR = adcLSR;
			light = lightL + lightR;

			if (state != S_IDLE && state != S_SAFETY) checkObstacles();

			switch (state) {
			case S_SCAN:     doScan(); break;
			case S_TURN:     doTurn(); break;
			case S_APPROACH: doApproach(); break;
			case S_REVERSE:  doReverse(); break;
			case S_ESCAPE:   doEscape(); break;
			case S_AVOID:    doAvoid(); break;
			case S_ARRIVED:  doArrived(); break;
			default: break;
			}

			if ((tick % 5) == 0) checkSafety();
			if ((tick % 10) == 0) updateLeds();
		}

		if (teleInterval && getStopwatch4() >= teleInterval) {
			setStopwatch4(0);
			emitTelemetry();
		}
	}
	return 0;
}
