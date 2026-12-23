/*
 * Sets up DSi-mode WiFi for a DS game: finds the saved WPA2 network, then points
 * the game's wireless manager and connection settings at the in-game engine. The
 * game is only changed if everything needed was found.
 */

#pragma GCC optimize("Os", "no-ipa-ra") // See twl_wifi_probe.c

#include <stddef.h> // NULL
#include <nds/arm7/serial.h>
#include "locations.h"
#include "find.h"
#include "debug_file.h"
#include "tonccpy.h"
#include "twl_wifi_probe.h"
#include "twl_wifi_setup.h"

typedef struct {
	wmBridgeGame game;
	u32 wlRequest; // Position in the ARM7 binary, in words
	u32 nvramCalls[WFC_NVRAM_COUNT];
	u32 nvramCallAddrs[WFC_NVRAM_COUNT]; // Where they run
	u32 nvramFuncAddrs[WFC_NVRAM_COUNT];
} gameWifi;

static twlWifiProfile profile;
static wmBridgeAp ap;
static bool networkFound = false;

static bool findGameWifi(const u32* arm7, u32 size, gameWifi* wifi) {
	const u32 ram = (u32)arm7;

	if (!findWmBridgeGame(arm7, size, ram, &wifi->game, &wifi->wlRequest) || !findNvramCalls(arm7, size, wifi->nvramCalls)) {
		return false;
	}
	for (u32 i = 0; i < WFC_NVRAM_COUNT; i++) {
		const u32 call = wifi->nvramCalls[i];
		wifi->nvramCallAddrs[i] = arm7RunAddress(arm7, size, ram, call);
		wifi->nvramFuncAddrs[i] = arm7RunAddress(arm7, size, ram, armCallTarget(arm7, call));
		if (!wifi->nvramCallAddrs[i] || !wifi->nvramFuncAddrs[i]) {
			return false;
		}
	}

	// Later SDKs keep a copy of the wireless code, which patchVramWifiBinaryLoad
	// moves to the same memory
	return CARDENGINEI_ARM7_WRAM + arm7WirelessCopySize(arm7, size, ram) <= TWL_WIFI_DATA_LOCATION;
}

void twlWifiFindNetwork(const tNDSHeader* ndsHeader, u32 ce7Location, bool logging) {
	gameWifi wifi;
	const bool usable = (ce7Location == CARDENGINEI_ARM7_LOCATION)
		&& findGameWifi(ndsHeader->arm7destination, ndsHeader->arm7binarySize, &wifi);

	dbg_printf("DSi-mode WiFi for this game : ");
	dbg_hexa(usable);
	dbg_printf("\n");
	networkFound = false;
	if (usable || logging) {
		networkFound = twlWifiStartFirmware(logging, &profile, &ap) && usable;
	}
}

void twlWifiPatchGame(const cardengineArm7* ce7, const tNDSHeader* ndsHeader, u32 arm7Size, const wfcSavedId* savedId) {
	u32* arm7 = (u32*)ndsHeader->arm7destination;
	const twlWifiEngine* engine = ((u32)ce7 == CARDENGINEI_ARM7_LOCATION) ? ce7->patches->twlWifi : NULL;
	gameWifi wifi;

	const bool patch = networkFound && engine && findGameWifi(arm7, arm7Size, &wifi);
	if (patch) {
		toncset((u8*)engine->dataStart, 0, engine->dataEnd - engine->dataStart);

		// The connection slots are right before the user settings
		u16 userSettings = 0;
		u8 realSlot[WFC_SLOT_SIZE];
		u8 addresses[WFC_ADDRESSES_SIZE];
		readFirmware(0x20, &userSettings, sizeof(userSettings));
		const u32 slotAddr = userSettings*8 - 0x400;
		readFirmware(slotAddr, realSlot, sizeof(realSlot));
		engine->setup->profile = profile;
		twlWifiSavedAddresses(addresses);
		wfcSlotBuild(engine->slot, slotAddr, realSlot, savedId, engine->setup->profile.ssid, addresses);
		for (u32 i = 0; i < WFC_NVRAM_COUNT; i++) {
			engine->slot->orig[i] = wifi.nvramFuncAddrs[i];
			arm7[wifi.nvramCalls[i]] = 0xEB000000 | (((engine->nvramHooks[i] - wifi.nvramCallAddrs[i] - 8) >> 2) & 0xFFFFFF); // bl
		}

		engine->setup->game = wifi.game;
		engine->setup->ap = ap;
		arm7[wifi.wlRequest] = 0xE51FF004; // ldr pc, [pc, #-4]
		arm7[wifi.wlRequest+1] = engine->wlRequestHook;
		engine->setup->ready = 1;
	}
	toncset(&profile, 0, sizeof(profile));

	dbg_printf("DSi-mode WiFi hooked : ");
	dbg_hexa(patch);
	dbg_printf("\n\n");
}
