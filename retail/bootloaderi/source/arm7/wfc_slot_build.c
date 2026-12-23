/*
 * Builds the DS connection slot a game sees in place of the real slot 1. See
 * cardenginei/arm7/source/wfc_slot.c for how the game gets to see it.
 */

#ifndef LOADERTYPE2 // Only for DSiWare, and short of space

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

void wfcSlotBuild(wfcSlot* slot, u32 flashAddr, const u8* real, const wfcSavedId* saved, const u8* ssid, const u8* addresses) {
	u8* data = slot->data;
	const bool realSet = (crc16(real, WFC_SLOT_CRC) == (real[WFC_SLOT_CRC] | (real[WFC_SLOT_CRC+1] << 8)));

	slot->ssid = ssid;
	for (u32 i = 0; i < WFC_ADDRESSES_SIZE; i++) {
		slot->addresses[i] = addresses[i];
	}
	// 0 means automatic. A DNS server set for DS games is likely there to reach a
	// replacement for Nintendo's servers.
	u8* dns = &slot->addresses[WFC_SLOT_DNS - WFC_SLOT_ADDRESSES];
	if (realSet && real[WFC_SLOT_STATUS] != 0xFF && (dns[0] | dns[1] | dns[2] | dns[3]) == 0) {
		for (u32 i = 0; i < WFC_DNS_SIZE; i++) {
			dns[i] = real[WFC_SLOT_DNS+i];
		}
	}

	for (u32 i = 0; i < WFC_SLOT_SIZE; i++) {
		data[i] = 0;
	}
	for (u32 i = 0; i < 32; i++) {
		data[WFC_SLOT_SSID+i] = ssid[i];
	}
	for (u32 i = 0; i < WFC_ADDRESSES_SIZE; i++) {
		data[WFC_SLOT_ADDRESSES+i] = slot->addresses[i];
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

#endif // LOADERTYPE2
