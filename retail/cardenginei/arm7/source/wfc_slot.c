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

#include "wfc_slot.h"

#define PAGE_SIZE	0x100
#define SECTOR_SIZE	0x10000

typedef void (*nvramRead)(u32 addr, u32 len, u8* dst);
typedef void (*nvramWrite)(u32 addr, u16 len, const u8* src);
typedef void (*nvramErase)(u32 addr);

wfcSlot wfcVirtualSlot;

static u16 crc16(const u8* data, u32 len) {
	u16 crc = 0;
	while (len--) {
		crc ^= *data++;
		for (int i = 0; i < 8; i++) {
			crc = (crc >> 1) ^ ((crc & 1) ? 0xA001 : 0);
		}
	}
	return crc;
}

void wfcSlotBuild(wfcSlot* slot, u32 flashAddr, const u8* real, const u8* ssid, u32 ssidLen) {
	u8* data = slot->data;
	const bool realSet = (crc16(real, WFC_SLOT_CRC) == (real[WFC_SLOT_CRC] | (real[WFC_SLOT_CRC+1] << 8)));

	// No address, gateway or DNS means automatic
	for (u32 i = 0; i < WFC_SLOT_SIZE; i++) {
		data[i] = 0;
	}
	for (u32 i = 0; i < ssidLen && i < 32; i++) {
		data[WFC_SLOT_SSID+i] = ssid[i];
	}
	data[WFC_SLOT_USED] = 1;
	if (realSet) {
		data[WFC_SLOT_USED] |= real[WFC_SLOT_USED] & 6;
		// Friend codes belong to this ID, so it has to stay the same
		for (u32 i = WFC_SLOT_USER_ID; i < WFC_SLOT_CRC; i++) {
			data[i] = real[i];
		}
	}

	const u16 crc = crc16(data, WFC_SLOT_CRC);
	data[WFC_SLOT_CRC] = crc & 0xFF;
	data[WFC_SLOT_CRC+1] = crc >> 8;
	slot->flashAddr = flashAddr;
}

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

void wfcReadHook(u32 addr, u32 len, u8* dst) {
	((nvramRead)wfcVirtualSlot.orig[WFC_NVRAM_READ])(addr, len, dst);
	overlay(addr, len, dst);
}

void wfcFastReadHook(u32 addr, u32 len, u8* dst) {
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
	return true;
}

void wfcPageWriteHook(u32 addr, u16 len, const u8* src) {
	if (!capture(addr, len, src, false)) {
		((nvramWrite)wfcVirtualSlot.orig[WFC_NVRAM_PAGE_WRITE])(addr, len, src);
	}
}

void wfcPageProgramHook(u32 addr, u16 len, const u8* src) {
	if (!capture(addr, len, src, true)) {
		((nvramWrite)wfcVirtualSlot.orig[WFC_NVRAM_PAGE_PROGRAM])(addr, len, src);
	}
}

void wfcPageEraseHook(u32 addr) {
	if (overlaps(addr & ~(PAGE_SIZE-1), PAGE_SIZE)) {
		for (u32 i = 0; i < WFC_SLOT_SIZE; i++) {
			wfcVirtualSlot.data[i] = 0xFF;
		}
		return;
	}
	((nvramErase)wfcVirtualSlot.orig[WFC_NVRAM_PAGE_ERASE])(addr);
}

// This would take the real slots with it, and no game needs it
void wfcSectorEraseHook(u32 addr) {
	if (!overlaps(addr & ~(SECTOR_SIZE-1), SECTOR_SIZE)) {
		((nvramErase)wfcVirtualSlot.orig[WFC_NVRAM_SECTOR_ERASE])(addr);
	}
}

#endif // TWL_WIFI
