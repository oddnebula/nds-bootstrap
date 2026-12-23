#ifndef WFC_SLOT_H
#define WFC_SLOT_H

#include <nds/ndstypes.h>

#define WFC_SLOT_SIZE		0x100
#define WFC_SLOT_SSID		0x40
#define WFC_SLOT_WEP_MODE	0xE6
#define WFC_SLOT_STATUS		0xE7 // 0 = set up by hand, 0xFF = not set up
#define WFC_SLOT_USED		0xEF // One bit per connection that's set up
#define WFC_SLOT_USER_ID	0xF0
#define WFC_SLOT_CRC		0xFE

// The game's own flash functions, and the calls to them in its flash dispatcher
enum {
	WFC_NVRAM_READ,
	WFC_NVRAM_FAST_READ,
	WFC_NVRAM_PAGE_WRITE,
	WFC_NVRAM_PAGE_PROGRAM,
	WFC_NVRAM_PAGE_ERASE,
	WFC_NVRAM_SECTOR_ERASE,
	WFC_NVRAM_COUNT
};

typedef struct {
	u32 flashAddr;			// Where DS connection slot 1 is in flash, 0 = off
	u32 orig[WFC_NVRAM_COUNT];	// The game's functions, at their running address
	u8 data[WFC_SLOT_SIZE];		// What the game sees there
} wfcSlot;

extern wfcSlot wfcVirtualSlot;

// Fills in the slot. real is what flash holds there now, for the WFC user ID.
void wfcSlotBuild(wfcSlot* slot, u32 flashAddr, const u8* real, const u8* ssid, u32 ssidLen);

void wfcReadHook(u32 addr, u32 len, u8* dst);
void wfcFastReadHook(u32 addr, u32 len, u8* dst);
void wfcPageWriteHook(u32 addr, u16 len, const u8* src);
void wfcPageProgramHook(u32 addr, u16 len, const u8* src);
void wfcPageEraseHook(u32 addr);
void wfcSectorEraseHook(u32 addr);

#endif // WFC_SLOT_H
