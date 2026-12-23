/*
 * Joins the game's wireless manager to the DSi-mode WiFi driver.
 *
 * All of the game's commands to the old radio's driver go through one function.
 * Commands for the saved WPA2 network are answered here, and everything else
 * still goes to the old radio, so local wireless keeps working. The game's own
 * code keeps doing its callbacks and state, and never sees a difference.
 *
 * To the game the network is an open one. WPA2 stays between here and the router.
 */

#ifdef TWL_WIFI

#pragma GCC optimize("Os", "no-ipa-ra") // See twl_wifi_probe.c

#include <stddef.h> // NULL
#include <nds/system.h>
#include <nds/bios.h>
#include "wm_bridge.h"

#define REG_GPIO_WIFI	*(vu16*)0x4004C04

// Messages: a 12 byte header, the code, the body's length in halfwords, the body,
// and then room for the reply in the same form
#define MSG_CODE		12
#define MSG_LENGTH		14
#define MSG_BODY		16

#define WL_MLME_RESET		0x0000
#define WL_MLME_POWER		0x0001
#define WL_MLME_SCAN		0x0002
#define WL_MLME_JOIN		0x0003
#define WL_MLME_AUTH		0x0004
#define WL_MLME_DEAUTH		0x0005
#define WL_MLME_ASSOC		0x0006
#define WL_MA_DATA		0x0100
#define WL_MA_CLEAR		0x0104
#define WL_PARAMETERS		0x0200 // And up
#define WL_GET_STATE		0x0308
#define WL_STATE_ASSOCIATED	0x40
#define WL_IND_DEAUTH		0x0085
#define WL_IND_DATA		0x0180

// The wireless manager's work area
#define WMSP_EVENT_QUEUE	0x28
#define WMSP_REPLY_QUEUE	0x58
#define WMSP_HEAP_ID		0x1544
#define WMSP_HEAP		0x1548

#define DESC_SIZE		64
#define FRAME_HDR		44
#define LLC_SIZE		8
#define IP_UDP			17
#define DHCP_CLIENT_PORT	68
#define JOIN_FRAMES		900
#define LEAVE_FRAMES		300
#define SEND_FRAMES		30
#define SIGNAL			((60 - 25) << 2)

typedef u8* (*requestFunc)(u8* request);
typedef u32 (*sendFunc)(u32 queue, void* message, u32 flags);
typedef u32 (*receiveFunc)(u32 queue, void** message, u32 flags);
typedef void* (*allocFunc)(s32 id, s32 heap, u32 size);
typedef void (*freeFunc)(s32 id, s32 heap, void* ptr);

typedef enum {
	WAIT_NONE,
	WAIT_JOIN,
	WAIT_LEAVE,
	WAIT_SEND
} waitKind;

// Part of the engine's file, so it's 0 unless the bootloader set this up. The
// rest is in memory that only gets cleared then.
static wmBridgeSetup setup __attribute__((section(".data")));
#define game	setup.game
#define ap	setup.ap
#define ssid	setup.profile.ssid
#define ssidLen	setup.profile.ssidLen

static bool started = false;

static bool joined = false;
static bool haveRadio = false;
static volatile waitKind waiting = WAIT_NONE;
static u32 waitFrames = 0;
static bool waitOk = false;
static bool sendStarted = false;
static u8* waitRequest = NULL;

static u8 gameIp[4]; // From what the game sends
static bool hasIp = false;

wmBridgeStats wmBridgeCounts;

static inline u16 get16(const u8* p) {
	return p[0] | (p[1] << 8);
}

static inline void put16(u8* p, u16 val) {
	p[0] = val & 0xFF;
	p[1] = val >> 8;
}

static void copy(u8* dst, const u8* src, u32 len) {
	while (len--) {
		*dst++ = *src++;
	}
}

static void clear(u8* dst, u32 len) {
	while (len--) {
		*dst++ = 0;
	}
}

static bool same(const u8* a, const u8* b, u32 len) {
	while (len--) {
		if (*a++ != *b++) {
			return false;
		}
	}
	return true;
}

static inline u8* replyOf(u8* request) {
	return request + MSG_BODY + get16(request + MSG_LENGTH)*2;
}

// Blocks this thread, not the game, until wmBridgeTick answers
static bool waitFor(waitKind kind, u32 frames, u8* request) {
	void* message;
	waitRequest = request;
	waitFrames = frames;
	waitOk = false;
	sendStarted = false;
	waiting = kind;
	((receiveFunc)game.receiveMessage)(game.wmspW + WMSP_REPLY_QUEUE, &message, 1);
	return waitOk;
}

static void answer(bool ok) {
	waitOk = ok;
	waiting = WAIT_NONE;
	((sendFunc)game.sendMessage)(game.wmspW + WMSP_REPLY_QUEUE, waitRequest, 0);
}

static void leave(void) {
	joined = false;
	twlWifiDisconnect();
	waitFor(WAIT_LEAVE, LEAVE_FRAMES, NULL);
}

static u8* toOldRadio(u8* request) {
	if (haveRadio && !joined) {
		leave(); // It's still being handed back
	}
	return ((requestFunc)(u32)game.wlRequestStart)(request); // What was replaced, then the rest
}

static u8* newEvent(u16 code, u32 bodySize) {
	u8* message = ((allocFunc)game.allocFromHeap)(*(s32*)(game.wmspW + WMSP_HEAP_ID), *(s32*)(game.wmspW + WMSP_HEAP), MSG_BODY + bodySize);
	if (message) {
		clear(message, MSG_BODY + (bodySize < FRAME_HDR ? bodySize : FRAME_HDR));
		put16(message + MSG_CODE, code);
		put16(message + MSG_LENGTH, (bodySize + 1)/2);
	}
	return message;
}

// The game frees it afterwards
static void postEvent(u8* message) {
	if (!((sendFunc)game.sendMessage)(game.wmspW + WMSP_EVENT_QUEUE, message, 0)) {
		wmBridgeCounts.noRoom++;
		((freeFunc)game.freeToHeap)(*(s32*)(game.wmspW + WMSP_HEAP_ID), *(s32*)(game.wmspW + WMSP_HEAP), message);
	}
}

static bool scanWantsUs(const u8* request) {
	const u8* bssid = request + MSG_BODY;
	const u32 wantedLen = get16(request + 22);

	if (!(bssid[0] & 1) && !same(bssid, ap.bssid, 6)) {
		return false;
	}
	if (wantedLen != 0 && (wantedLen != ssidLen || !same(request + 24, ssid, ssidLen))) {
		return false;
	}
	for (u32 i = 0; i < 16 && request[58+i] != 0; i++) {
		if (request[58+i] == ap.channel) {
			return true;
		}
	}
	return false;
}

// Adds our access point to what the old radio found
static void addToScan(u8* reply, u32 room) {
	u8* count = reply + 8;
	if (get16(reply + 4) != 0) {
		return;
	}

	u32 pos = 10;
	for (u32 i = 0; i < get16(count); i++) {
		u8* desc = reply + pos;
		if (same(desc + 4, ap.bssid, 6)) {
			desc[0x2C] &= ~0x10; // Seen by the old radio too, as an encrypted network
			return;
		}
		pos += get16(desc)*2;
	}
	if (pos + DESC_SIZE > 4 + room) {
		return;
	}

	u8* desc = reply + pos;
	clear(desc, DESC_SIZE);
	put16(desc, DESC_SIZE/2);
	desc[2] = SIGNAL;
	copy(desc + 0x04, ap.bssid, 6);
	put16(desc + 0x0A, ssidLen);
	copy(desc + 0x0C, ssid, ssidLen);
	put16(desc + 0x2C, 0x0021); // Access point, short preamble
	put16(desc + 0x2E, 0x0003); // 1 and 2 Mbps required
	put16(desc + 0x30, 0x000F); // up to 11 Mbps supported
	put16(desc + 0x32, 100); // Beacon period
	put16(desc + 0x34, 1); // DTIM period
	put16(desc + 0x36, ap.channel);
	put16(count, get16(count) + 1);
}

__attribute__((used)) static u8* wmBridgeRequest(u8* request) {
	const u16 code = get16(request + MSG_CODE);
	u8* reply = replyOf(request);

	if (code == WL_MLME_SCAN && !joined) {
		const u32 room = get16(reply + 2)*2;
		const bool wanted = scanWantsUs(request);
		u8* result = toOldRadio(request);
		if (wanted) {
			addToScan(reply, room);
		}
		return result;
	}

	if (code == WL_MLME_JOIN) {
		if (haveRadio) {
			leave();
		}
		if (!same(request + 20 + 4, ap.bssid, 6)) {
			return toOldRadio(request);
		}

		haveRadio = true;
		twlWifiConnect();
		joined = waitFor(WAIT_JOIN, JOIN_FRAMES, request);
		if (joined) {
			wmBridgeCounts.joins++;
		} else {
			wmBridgeCounts.failedJoins++;
		}
		if (!joined) {
			leave();
		}
		put16(reply + 4, joined ? 0 : 7);
		put16(reply + 6, 0);
		copy(reply + 8, ap.bssid, 6);
		return request;
	}

	if (!joined) {
		return toOldRadio(request);
	}

	switch (code) {
		case WL_MLME_AUTH:
			put16(reply + 4, 0);
			put16(reply + 6, 0);
			return request;
		case WL_MLME_ASSOC:
			put16(reply + 4, 0);
			put16(reply + 6, 0);
			put16(reply + 8, 1); // Association ID
			return request;
		case WL_MA_DATA:
			// Like a radio, no error for a packet that got lost
			waitFor(WAIT_SEND, SEND_FRAMES, request);
			put16(reply + 4, 0);
			put16(reply + 6, 0);
			return request;
		case WL_MLME_DEAUTH:
			leave();
			put16(reply + 4, 0);
			return request;
		case WL_MLME_POWER:
		case WL_MA_CLEAR: // Nothing is queued here
			put16(reply + 4, 0);
			return request;
		case WL_GET_STATE: // Decides whether a reset leaves the network first
			put16(reply + 4, 0);
			put16(reply + 6, WL_STATE_ASSOCIATED);
			return request;
		case WL_MLME_RESET:
			leave();
			return toOldRadio(request);
	}
	if (code >= WL_PARAMETERS) {
		return toOldRadio(request); // Settings, kept in the old driver's memory
	}
	put16(reply + 4, 1); // Would need the old radio
	return request;
}

// The game jumps here with an ldr to pc, which can't switch to Thumb on an ARM7
__attribute__((naked, target("arm"))) static void wmBridgeEntry(void) {
	__asm__ volatile(
		"ldr r1, =wmBridgeRequest\n"
		"bx r1\n"
		".ltorg\n"
	);
}

// Networks can have a lot of traffic meant for everyone. The old radio left most of
// it out, and the game's few buffers fill up with it, losing what the game waits for.
static bool gameWants(const u8* dst, const u8* data, u32 len) {
	if (!(dst[0] & 1)) {
		return true;
	}
	if (dst[0] != 0xFF || len < LLC_SIZE + 28 || data[6] != 0x08) {
		return false;
	}
	const u8* ip = data + LLC_SIZE;
	if (data[7] == 0x06) { // ARP
		return hasIp && same(ip + 24, gameIp, 4);
	}
	// Only the answer to a request for an address
	const u32 port = (ip[0] & 15)*4 + 2;
	return data[7] == 0x00 && ip[9] == IP_UDP && LLC_SIZE + port + 2 <= len && ip[port] == 0 && ip[port+1] == DHCP_CLIENT_PORT;
}

void twlWifiReceived(const u8* dst, const u8* src, const u8* data, u32 len) {
	if (!joined || len > TWL_WIFI_MAX_DATA) {
		return;
	}
	wmBridgeCounts.received++;
	if (!gameWants(dst, data, len)) {
		return;
	}
	wmBridgeCounts.passedOn++;
	u8* message = newEvent(WL_IND_DATA, FRAME_HDR + len);
	if (!message) {
		wmBridgeCounts.noRoom++;
		return;
	}
	u8* frame = message + MSG_BODY;
	put16(frame + 6, len);
	frame[14] = 20; // 2 Mbps
	frame[15] = SIGNAL;
	copy(frame + 24, dst, 6);
	copy(frame + 30, src, 6);
	copy(frame + FRAME_HDR, data, len);
	postEvent(message);
}

static bool sendWaiting(void) {
	const u8* frame = waitRequest + MSG_BODY;
	const u8* data = *(const u8* const*)(frame + 44);
	const u32 len = get16(frame + 6);
	if (len >= LLC_SIZE + 20 && data[6] == 0x08 && data[7] == 0x00) {
		copy(gameIp, data + LLC_SIZE + 12, 4);
		hasIp = (gameIp[0] != 0);
	}
	return twlWifiSend(frame + 24, data, len);
}

void wmBridgeTick(void) {
	if (!setup.ready) {
		return;
	}
	if (!started) {
		started = true;
		twlWifiInit(&setup.profile);
	}
	if (waiting == WAIT_SEND && !sendStarted) {
		sendStarted = sendWaiting();
	}
	twlWifiTick();
	const twlWifiStatus status = twlWifiGetStatus();

	switch (waiting) {
		case WAIT_NONE:
			break;
		case WAIT_JOIN:
			if (status == TWL_WIFI_ONLINE) {
				answer(true);
			} else if (--waitFrames == 0) {
				answer(false);
			}
			break;
		case WAIT_LEAVE:
			if (status == TWL_WIFI_OFF || --waitFrames == 0) {
				REG_GPIO_WIFI |= BIT(8); // Back to the old radio
				haveRadio = false;
				wmBridgeCounts.changed = true;
				answer(true);
			}
			break;
		case WAIT_SEND:
			if (sendStarted && !twlWifiSending()) {
				wmBridgeCounts.sent++;
				answer(true);
			} else if (--waitFrames == 0) {
				wmBridgeCounts.notSent++;
				twlWifiCancelSend(); // The packet is the game's again
				answer(false);
			}
			break;
	}

	// The router dropped us. Tell the game, as the old driver would.
	if (joined && status != TWL_WIFI_ONLINE) {
		u8* message = newEvent(WL_IND_DEAUTH, 8);
		if (message) {
			joined = false;
			wmBridgeCounts.drops++;
			twlWifiDisconnect();
			copy(message + MSG_BODY, ap.bssid, 6);
			put16(message + MSG_BODY + 6, 1);
			postEvent(message);
		}
	}

	if (haveRadio && !joined && waiting == WAIT_NONE && status == TWL_WIFI_OFF) {
		REG_GPIO_WIFI |= BIT(8);
		haveRadio = false;
	}
}

// The game is restarting, so its threads are gone. Leaves the network, waiting
// for the chip, so the old radio is there again.
void wmBridgeStop(void) {
	if (!setup.ready || !started) {
		return;
	}
	joined = false;
	waiting = WAIT_NONE;
	twlWifiCancelSend();
	twlWifiDisconnect();
	for (int i = 0; i < LEAVE_FRAMES && twlWifiGetStatus() != TWL_WIFI_OFF; i++) {
		while (REG_VCOUNT != 191) swiDelay(100);
		while (REG_VCOUNT == 191) swiDelay(100);
		twlWifiTick();
	}
	REG_GPIO_WIFI |= BIT(8);
	haveRadio = false;
}

bool wmBridgeReady(void) {
	return setup.ready;
}

// Another program was loaded, without the hooks and maybe over the driver's data
void wmBridgeDisable(void) {
	setup.ready = 0;
}

extern u8 __wifi_data_start[];
extern u8 __wifi_data_end[];

const twlWifiEngine twlWifiEngineInfo = {
	(u32)wmBridgeEntry,
	{(u32)wfcReadHook, (u32)wfcFastReadHook, (u32)wfcPageWriteHook, (u32)wfcPageProgramHook, (u32)wfcPageEraseHook, (u32)wfcSectorEraseHook},
	&setup,
	&wfcVirtualSlot,
	(u32)__wifi_data_start,
	(u32)__wifi_data_end
};

#endif // TWL_WIFI
