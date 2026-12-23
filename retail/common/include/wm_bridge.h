#ifndef WM_BRIDGE_H
#define WM_BRIDGE_H

#include <nds/ndstypes.h>
#include "twl_wifi.h"

// Places in the game's wireless manager, at their running address
typedef struct {
	u32 wlRequest;	// WMSP_WlRequest, which sends every command to the old radio's driver
	u32 wmspW;	// The wireless manager's work area
	u32 sendMessage;
	u32 receiveMessage;
	u32 allocFromHeap;
	u32 freeToHeap;
} wmBridgeGame;

// The access point the bootloader's scan found for the saved network
typedef struct {
	u8 bssid[6];
	u8 channel;
} wmBridgeAp;

void wmBridgeInit(const wmBridgeGame* game, const twlWifiProfile* profile, const wmBridgeAp* ap);
void wmBridgeTick(void); // Once a frame
void wmBridgeEntry(void); // Goes in place of WMSP_WlRequest. ARM code, like the game's.

#endif // WM_BRIDGE_H
