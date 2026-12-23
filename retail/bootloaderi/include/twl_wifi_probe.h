#ifndef TWL_WIFI_PROBE_H
#define TWL_WIFI_PROBE_H

#include "wm_bridge.h"

// Looks for a saved WPA2 network, and with join set also tests joining it. True
// if one was found and worked, with what the in-game engine needs to know.
bool twlWifiStartFirmware(bool join, twlWifiProfile* profile, wmBridgeAp* ap);

// The IP and DNS settings saved with that network, laid out as in a DS slot
void twlWifiSavedAddresses(u8* addresses);

#endif // TWL_WIFI_PROBE_H
