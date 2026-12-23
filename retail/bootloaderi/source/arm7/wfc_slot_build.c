/*
 * Builds the DS connection slot a game sees in place of the real slot 1. See
 * cardenginei/arm7/source/wfc_slot.c for how the game gets to see it.
 */

#pragma GCC optimize("Os", "no-ipa-ra") // See twl_wifi_probe.c

#include "wfc_slot.h"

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

void wfcSlotBuild(wfcSlot* slot, u32 flashAddr, const u8* real, const wfcSavedId* saved, const u8* ssid, u32 ssidLen) {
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
	} else if (saved->magic == WFC_ID_MAGIC) {
		for (u32 i = 0; i < sizeof(saved->id); i++) {
			data[WFC_SLOT_USER_ID+i] = saved->id[i];
		}
	}

	const u16 crc = crc16(data, WFC_SLOT_CRC);
	data[WFC_SLOT_CRC] = crc & 0xFF;
	data[WFC_SLOT_CRC+1] = crc >> 8;
	slot->flashAddr = flashAddr;
	slot->changed = 0;
}
