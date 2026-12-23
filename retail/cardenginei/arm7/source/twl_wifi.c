/*
 * DSi-mode WiFi while a DS game runs. The driver is the bootloader's, on its own
 * stack: whenever it would wait, it returns to the game until the next frame.
 */

#ifdef TWL_WIFI

#pragma GCC optimize("Os", "no-ipa-ra") // See twl_wifi_probe.c

#include "twl_wifi.h"

#define TWL_WIFI_ENGINE
#define HTC_POLL_TRIES		24 // Frames
#define HTC_MAX_SEND		1664
#define WIFI_CLOCK		0x01 // HCLK/4

static void wifiWait(u32 cycles);
static bool wifiWanted = false;
#define wifiStopping() (!wifiWanted)

#include "../../../bootloaderi/source/arm7/twl_wifi_wpa.c"
#include "../../../bootloaderi/source/arm7/twl_wifi_probe.c"

#define STACK_WORDS		384
#define DELAY_PER_FRAME		0x22000 // swiDelay units in a frame
#define MESSAGES_PER_FRAME	4
#define RETRY_FRAMES		180
#define STACK_GUARD		0x57494649

static twlWifiProfile wifiProfile;
static twlWifiStatus wifiStatus = TWL_WIFI_OFF;

static u8 sendDst[6];
static const u8* sendData = NULL; // Still the caller's
static u32 sendLen = 0;

static u32 wifiStack[STACK_WORDS];
static u32 wifiSp = 0; // The driver's stack while the game runs, and the other way around
static bool inDriver = false;

// Swaps to the other stack. Both sides only expect r4-r11 to survive a call.
__attribute__((naked, noinline, target("arm"))) static void wifiSwitch(u32* sp __attribute__((unused))) {
	__asm__ volatile(
		"push {r4-r11, lr}\n"
		"ldr r1, [r0]\n"
		"str sp, [r0]\n"
		"mov sp, r1\n"
		"pop {r4-r11, lr}\n"
		"bx lr\n"
	);
}

static void nextFrame(void) {
	wifiSwitch(&wifiSp);
}

static void wifiWait(u32 cycles) {
	do {
		nextFrame();
		cycles = (cycles > DELAY_PER_FRAME) ? (cycles - DELAY_PER_FRAME) : 0;
	} while (cycles);
}

static void readSavedNetworks(void) {
	copyBytes(savedNetworks[0].ssid, wifiProfile.ssid, sizeof(wifiProfile.ssid));
	copyBytes(savedNetworks[0].pmk, wifiProfile.pmk, sizeof(wifiProfile.pmk));
	savedNetworks[0].ssidLen = wifiProfile.ssidLen;
	savedCount = 1;
}

static bool sendPending(void) {
	if (!wmiBegin() || sendLen == 0) {
		return false; // Taken back while this waited
	}
	const u32 mac = HTC_HDR + 2;
	txCopy(mac, sendDst, sizeof(sendDst));
	txCopy(mac + 6, selfMac, sizeof(selfMac));
	txPutBe16(mac + 12, sendLen);
	txCopy(mac + 14, sendData, sendLen);
	txBuf[0] = wmiDataEndpoint;
	txBuf[1] = HTC_FLAG_NEED_CREDIT_UPDATE;
	htcCredits--;
	const u32 len = sendLen;
	sendLen = 0;
	return htcSend(2 + 14 + len);
}

static int wifiStayOnline(void) {
	wifiStatus = TWL_WIFI_ONLINE;
	htcPollTries = 1;
	while (wifiWanted && !wifiDisconnected && !sdioError) {
		for (int i = 0; i < MESSAGES_PER_FRAME && wmiPump(); i++);
		if (sendLen != 0 && htcCredits != 0 && !wifiDisconnected) {
			sendPending();
		}
		nextFrame();
	}
	htcPollTries = HTC_POLL_TRIES;
	if (!wifiDisconnected && !sdioError) {
		wmiCmd(WMI_CMD_DISCONNECT);
	}
	return 0;
}

static void resetState(void) {
	sdioError = false;
	htcPollTries = HTC_POLL_TRIES;
	htcCredits = 0;
	targetNetwork = NULL;
	targetSnr = 0;
	scanDone = false;
	channelsReady = false;
	wifiAssociated = false;
	wifiDisconnected = false;
	ptkReady = false;
	verifiedReplaySet = false;
	wpaBusy = false;
	wpaComplete = false;
	assocIeLen = 0;
	sendLen = 0;
}

static void wifiMain(void) {
	for (;;) {
		while (!wifiWanted) {
			wifiStatus = TWL_WIFI_OFF;
			nextFrame();
		}

		wifiStatus = TWL_WIFI_STARTING;
		resetState();
		REG_GPIO_WIFI &= ~BIT(8); // Select Atheros
		startFirmware();

		wifiStatus = wifiWanted ? TWL_WIFI_RETRYING : TWL_WIFI_OFF;
		sendLen = 0;
		for (int i = 0; i < RETRY_FRAMES && wifiWanted; i++) {
			nextFrame();
		}
	}
}

void twlWifiInit(const twlWifiProfile* profile) {
	wifiProfile = *profile;
	wifiWanted = false;
	wifiStatus = TWL_WIFI_OFF;
	wifiStack[0] = STACK_GUARD;

	// What wifiSwitch pops: r4-r11, then where to go
	u32* sp = wifiStack + STACK_WORDS - 10; // Keeps the stack 8-byte aligned
	for (int i = 0; i < 8; i++) {
		sp[i] = 0;
	}
	sp[8] = (u32)wifiMain;
	wifiSp = (u32)sp;
}

void twlWifiTick(void) {
	if (wifiSp == 0 || inDriver || wifiStack[0] != STACK_GUARD) {
		return;
	}
	inDriver = true;
	wifiSwitch(&wifiSp);
	inDriver = false;
}

void twlWifiConnect(void) {
	wifiWanted = true;
}

void twlWifiDisconnect(void) {
	wifiWanted = false;
}

twlWifiStatus twlWifiGetStatus(void) {
	return wifiStatus;
}

const u8* twlWifiGetMac(void) {
	return selfMac;
}

const u8* twlWifiGetBssid(void) {
	return apMac;
}

bool twlWifiSend(const u8* dst, const u8* data, u32 len) {
	if (wifiStatus != TWL_WIFI_ONLINE || sendLen != 0 || len == 0 || len > TWL_WIFI_MAX_DATA) {
		return false;
	}
	copyBytes(sendDst, dst, sizeof(sendDst));
	sendData = data;
	sendLen = len;
	return true;
}

bool twlWifiSending(void) {
	return sendLen != 0;
}

void twlWifiCancelSend(void) {
	sendLen = 0;
}

#endif // TWL_WIFI
