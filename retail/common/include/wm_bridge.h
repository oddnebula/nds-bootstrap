#ifndef WM_BRIDGE_H
#define WM_BRIDGE_H

#include <nds/ndstypes.h>
#include "twl_wifi.h"
#include "wfc_slot.h"

// Places in the game's wireless manager, at their running address
typedef struct {
	u32 wlRequest;	// WMSP_WlRequest, which sends every command to the old radio's driver
	u32 wmspW;	// The wireless manager's work area
	u32 sendMessage;
	u32 receiveMessage;
	u32 allocFromHeap;
	u32 freeToHeap;
	u32 wlRequestStart[4]; // Its first two instructions, then a jump to the rest
} wmBridgeGame;

// The access point the bootloader's scan found for the saved network
typedef struct {
	u8 bssid[6];
	u8 channel;
} wmBridgeAp;

// Filled in by the bootloader
typedef struct {
	u32 ready;
	wmBridgeGame game;
	twlWifiProfile profile;
	wmBridgeAp ap;
} wmBridgeSetup;

// What the bootloader needs from the in-game engine. The hooks are ARM code.
typedef struct twlWifiEngine {
	u32 wlRequestHook; // Goes in place of WMSP_WlRequest
	u32 nvramHooks[WFC_NVRAM_COUNT]; // Go in place of the calls in the flash dispatcher
	wmBridgeSetup* setup;
	wfcSlot* slot;
	u32 dataStart; // Has to be cleared first
	u32 dataEnd;
} twlWifiEngine;

// Saved in the game's patch offset cache file after leaving the network, to find
// out what went wrong. They keep counting until the game is closed.
#define WM_BRIDGE_STATS_FILE_OFFSET	0x1D0
typedef struct {
	u16 joins;
	u16 failedJoins;
	u16 drops; // By the router
	u16 sent;
	u16 notSent;
	u16 received;
	u16 passedOn; // To the game, without what it has no use for
	u16 noRoom; // The game couldn't take it
	bool changed; // Not saved
} wmBridgeStats;

extern wmBridgeStats wmBridgeCounts;

void wmBridgeTick(void); // Once a frame
void wmBridgeStop(void); // Before the game restarts
void wmBridgeDisable(void); // After wmBridgeStop, if something else gets loaded
bool wmBridgeReady(void);

#endif // WM_BRIDGE_H
