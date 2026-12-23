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

// If the real slot 1 was never set up, the user ID the game makes is kept in the
// game's patch offset cache file
#define WFC_ID_FILE_OFFSET	0x1E0
#define WFC_ID_MAGIC		0x4957 // WI
typedef struct {
	u8 id[WFC_SLOT_CRC - WFC_SLOT_USER_ID];
	u16 magic;
} __attribute__((aligned(4))) wfcSavedId;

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
	u32 changed;			// Frames until the user ID is saved, after a write
} wfcSlot;

extern wfcSlot wfcVirtualSlot;

// Fills in the slot, in the bootloader. real is what flash holds there now, for
// the WFC user ID, and saved is the ID to use if that slot isn't set up.
void wfcSlotBuild(wfcSlot* slot, u32 flashAddr, const u8* real, const wfcSavedId* saved, const u8* ssid, u32 ssidLen);

// True once after the game changed the slot, with what to save
bool wfcSlotTakeId(wfcSavedId* saved);

void wfcReadHook(u32 addr, u32 len, u8* dst);
void wfcFastReadHook(u32 addr, u32 len, u8* dst);
void wfcPageWriteHook(u32 addr, u16 len, const u8* src);
void wfcPageProgramHook(u32 addr, u16 len, const u8* src);
void wfcPageEraseHook(u32 addr);
void wfcSectorEraseHook(u32 addr);

#endif // WFC_SLOT_H
