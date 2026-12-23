/*
 * DS games won't go online without one of the DS connection slots filled, and
 * those can't hold a WPA2 network. This shows the game a filled slot 1 instead.
 *
 * The game's flash dispatcher calls these in place of its own functions. Reads
 * get the slot laid over what flash returned. Writes to the slot only change the
 * copy here, so the console's real settings are never modified.
 */

#ifdef TWL_WIFI

#pragma GCC optimize("Os", "no-ipa-ra") // See bootloaderi's twl_wifi_probe.c

#include <nds/bios.h>
#include "wfc_slot.h"

#define PAGE_SIZE	0x100
#define SECTOR_SIZE	0x10000

typedef void (*nvramRead)(u32 addr, u32 len, u8* dst);
typedef void (*nvramWrite)(u32 addr, u16 len, const u8* src);
typedef void (*nvramErase)(u32 addr);

wfcSlot wfcVirtualSlot; // Only used once the bootloader has cleared it and filled it in

#define SAVE_FRAMES	60 // The game erases and writes in several steps

// The game calls these from ARM code, and there is no BLX on an ARM7
#define HOOK	__attribute__((target("arm")))

static bool overlaps(u32 addr, u32 len) {
	const u32 slot = wfcVirtualSlot.flashAddr;
	return slot != 0 && addr < slot + WFC_SLOT_SIZE && slot < addr + len;
}

static void overlay(u32 addr, u32 len, u8* dst) {
	if (!overlaps(addr, len)) {
		return;
	}
	for (u32 i = 0; i < len; i++) {
		const u32 offset = addr + i - wfcVirtualSlot.flashAddr;
		if (offset < WFC_SLOT_SIZE) {
			dst[i] = wfcVirtualSlot.data[offset];
		}
	}
}

HOOK void wfcReadHook(u32 addr, u32 len, u8* dst) {
	((nvramRead)wfcVirtualSlot.orig[WFC_NVRAM_READ])(addr, len, dst);
	overlay(addr, len, dst);
}

HOOK void wfcFastReadHook(u32 addr, u32 len, u8* dst) {
	((nvramRead)wfcVirtualSlot.orig[WFC_NVRAM_FAST_READ])(addr, len, dst);
	overlay(addr, len, dst);
}

// Flash writes stay within a page, and the slot is a whole page
static bool capture(u32 addr, u32 len, const u8* src, bool program) {
	if (!overlaps(addr, len)) {
		return false;
	}
	for (u32 i = 0; i < len; i++) {
		const u32 offset = addr + i - wfcVirtualSlot.flashAddr;
		if (offset < WFC_SLOT_SIZE) {
			wfcVirtualSlot.data[offset] = program ? (wfcVirtualSlot.data[offset] & src[i]) : src[i];
		}
	}
	wfcVirtualSlot.changed = SAVE_FRAMES;
	return true;
}

HOOK void wfcPageWriteHook(u32 addr, u16 len, const u8* src) {
	if (!capture(addr, len, src, false)) {
		((nvramWrite)wfcVirtualSlot.orig[WFC_NVRAM_PAGE_WRITE])(addr, len, src);
	}
}

HOOK void wfcPageProgramHook(u32 addr, u16 len, const u8* src) {
	if (!capture(addr, len, src, true)) {
		((nvramWrite)wfcVirtualSlot.orig[WFC_NVRAM_PAGE_PROGRAM])(addr, len, src);
	}
}

HOOK void wfcPageEraseHook(u32 addr) {
	if (overlaps(addr & ~(PAGE_SIZE-1), PAGE_SIZE)) {
		for (u32 i = 0; i < WFC_SLOT_SIZE; i++) {
			wfcVirtualSlot.data[i] = 0xFF;
		}
		return;
	}
	((nvramErase)wfcVirtualSlot.orig[WFC_NVRAM_PAGE_ERASE])(addr);
}

// This would take the real slots with it, and no game needs it
HOOK void wfcSectorEraseHook(u32 addr) {
	if (!overlaps(addr & ~(SECTOR_SIZE-1), SECTOR_SIZE)) {
		((nvramErase)wfcVirtualSlot.orig[WFC_NVRAM_SECTOR_ERASE])(addr);
	}
}

// Games clear every slot if the others were never set up. They read back what they
// write, so the network can only be put back once they're done.
bool wfcSlotTakeId(wfcSavedId* saved) {
	if (wfcVirtualSlot.changed == 0 || --wfcVirtualSlot.changed != 0) {
		return false;
	}

	u8* data = wfcVirtualSlot.data;
	const bool erased = (data[WFC_SLOT_USED] == 0xFF);
	for (u32 i = 0; i < WFC_SLOT_CRC; i++) {
		if (i - WFC_SLOT_SSID < 32) {
			data[i] = wfcVirtualSlot.ssid[i - WFC_SLOT_SSID];
		} else if (i - WFC_SLOT_ADDRESSES < WFC_ADDRESSES_SIZE) {
			data[i] = wfcVirtualSlot.addresses[i - WFC_SLOT_ADDRESSES];
		} else if (i < WFC_SLOT_USED || erased) {
			data[i] = 0;
		} else if (i >= WFC_SLOT_USER_ID) {
			saved->id[i - WFC_SLOT_USER_ID] = data[i];
		}
	}
	data[WFC_SLOT_USED] |= 1;
	*(u16*)&data[WFC_SLOT_CRC] = swiCRC16(0, data, WFC_SLOT_CRC);

	saved->magic = WFC_ID_MAGIC;
	return !erased;
}

#endif // TWL_WIFI
