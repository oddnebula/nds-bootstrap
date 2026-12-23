#ifndef TWL_WIFI_H
#define TWL_WIFI_H

#include <nds/ndstypes.h>

// The saved WPA2 network, handed over by the bootloader
typedef struct {
	u8 ssid[32];
	u8 ssidLen;
	u8 pmk[32];
} twlWifiProfile;

typedef enum {
	TWL_WIFI_OFF,
	TWL_WIFI_STARTING,
	TWL_WIFI_ONLINE,
	TWL_WIFI_RETRYING
} twlWifiStatus;

#define TWL_WIFI_MAX_DATA	1508 // LLC header and packet

// Call twlWifiTick once a frame. It never waits.
void twlWifiInit(const twlWifiProfile* profile);
void twlWifiTick(void);
void twlWifiConnect(void);
void twlWifiDisconnect(void);
twlWifiStatus twlWifiGetStatus(void);
const u8* twlWifiGetMac(void);
const u8* twlWifiGetBssid(void);

// data starts at the LLC header, as in DS wireless frames. False if still busy
// with the last one.
bool twlWifiSend(const u8* dst, const u8* data, u32 len);

// The data has to stay there until this is false, or it's taken back
bool twlWifiSending(void);
void twlWifiCancelSend(void);

// Provided by the caller. Runs inside twlWifiTick.
void twlWifiReceived(const u8* dst, const u8* src, const u8* data, u32 len);

#endif // TWL_WIFI_H
