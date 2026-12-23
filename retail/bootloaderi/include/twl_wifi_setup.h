#ifndef TWL_WIFI_SETUP_H
#define TWL_WIFI_SETUP_H

#include <nds/ndstypes.h>
#include <nds/memory.h> // tNDSHeader
#include "cardengine_header_arm7.h"
#include "wfc_slot.h"

// Before patching: finds the saved WPA2 network, if this game could use it
void twlWifiFindNetwork(const tNDSHeader* ndsHeader, u32 ce7Location, bool logging);

// After patching: hooks the game up to the in-game driver, if that found one.
// dns has two servers to use instead of the saved ones, if the first isn't 0.
void twlWifiPatchGame(const cardengineArm7* ce7, const tNDSHeader* ndsHeader, u32 arm7Size, const wfcSavedId* savedId, const u8* dns);

#endif // TWL_WIFI_SETUP_H
