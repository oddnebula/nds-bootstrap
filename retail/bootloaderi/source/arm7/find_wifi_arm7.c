#include <stddef.h> // NULL
#include "find.h"
#include "debug_file.h"
#include "wfc_slot.h"
#include "wm_bridge.h"

extern u32 newArm7binarySize;

//
// WM (wireless manager) request dispatcher, ARM7
//
// WMSP_RequestThread receives WM API requests from the ARM9 over PXI and calls
// the handler at WmspRequestFuncTable[apiId]. The table layout is the same in
// every SDK build checked so far (pokediamond and pokeheartgold arm7):
//   0x0C WMSP_StartConnectEx, 0x0D WMSP_Disconnect, 0x11 WMSP_StartDCF,
//   0x12 WMSP_SetDCFData, 0x13 WMSP_EndDCF, 0x14 WMSP_SetWEPKey,
//   0x26 WMSP_StartScanEx, 0x27 WMSP_SetWEPKeyEx
// Everything below this table is the NTR-mode WL driver, so this is the seam a
// WPA implementation would hook.
//
// The dispatch is (registers differ between SDK builds):
//   cmp   rId, #count
//   ...
//   ldr   r1, [rTable, rId, lsl #2]
//   mov   lr, pc
//   bx    r1
//

#define WM_DISPATCH_CALL_LR  0xE1A0E00F // mov lr, pc
#define WM_DISPATCH_CALL_BX  0xE12FFF11 // bx r1
#define WM_DISPATCH_LDR      0xE7901100 // ldr r1, [rN, rM, lsl #2]
#define WM_DISPATCH_LDR_MASK 0xFFF0FFF0
#define WM_DISPATCH_CMP      0xE3500000 // cmp rM, #imm
#define WM_DISPATCH_LDR_PC   0xE59F0000 // ldr rN, [pc, #imm]

// table is the candidate in the loaded image, at runtime address tableAddr
static bool isWmRequestFuncTable(const u32* start, u32 t, u32 count, u32 tableAddr) {
	const u32 base = tableAddr - t*sizeof(u32); // runtime address of start[0]
	for (u32 i = 0; i < count; i++) {
		const u32 func = start[t+i];
		// Handlers are ARM code in the same module, placed before the table
		if ((func & 3) || func < base || func >= tableAddr) {
			return false;
		}
		// and start with an unconditional instruction
		if ((start[(func - base)/sizeof(u32)] & 0xF0000000) != 0xE0000000) {
			return false;
		}
	}
	return true;
}

u32* findWmRequestFuncTable(const u32* start, u32 size, u32* count) {
	const u32 len = size/sizeof(u32);

	for (u32 i = 1; i+1 < len; i++) {
		if (start[i] != WM_DISPATCH_CALL_LR || start[i+1] != WM_DISPATCH_CALL_BX
		 || (start[i-1] & WM_DISPATCH_LDR_MASK) != WM_DISPATCH_LDR) {
			continue;
		}
		const u32 rTable = (start[i-1] >> 16) & 0xF;
		const u32 rId = start[i-1] & 0xF;

		// cmp rId, #count
		u32 apiCount = 0;
		for (u32 j = 2; j <= 16 && j <= i; j++) {
			if ((start[i-j] & 0xFFFFFF00) == (WM_DISPATCH_CMP | (rId << 16))) {
				apiCount = start[i-j] & 0xFF;
				break;
			}
		}
		if (apiCount == 0) {
			continue;
		}

		// ldr rTable, =WmspRequestFuncTable
		u32 tableAddr = 0;
		u32 ldrPos = 0;
		for (u32 j = 2; j <= 32 && j <= i; j++) {
			if ((start[i-j] & 0xFFFFF000) == (WM_DISPATCH_LDR_PC | (rTable << 12))) {
				ldrPos = i-j;
				const u32 lit = ldrPos + 2 + (start[ldrPos] & 0xFFF)/sizeof(u32);
				if (lit < len) {
					tableAddr = start[lit];
				}
				break;
			}
		}
		if (tableAddr == 0) {
			continue;
		}

		// The WM code runs from an autoload section, so the table's load
		// address is not known yet. Find it by content.
		for (u32 t = i+2; t + apiCount <= len && t - i < 0x40000/sizeof(u32); t++) {
			if (isWmRequestFuncTable(start, t, apiCount, tableAddr)) {
				*count = apiCount;
				return (u32*)(start + t);
			}
		}
	}

	return NULL;
}

u32* findWmRequestFuncTableOffset(const tNDSHeader* ndsHeader, u32* count) {
	dbg_printf("findWmRequestFuncTableOffset:\n");

	u32* offset = findWmRequestFuncTable(ndsHeader->arm7destination, newArm7binarySize, count);

	if (offset) {
		dbg_printf("WM request func table found\n");
	} else {
		dbg_printf("WM request func table not found\n");
	}

	dbg_printf("\n");
	return offset;
}

//
// Flash dispatcher, ARM7 (NVRAM_ExecuteProcess)
//
// Games reach the DS connection settings through one function that calls the
// flash read, write and erase functions. This finds those six calls. The read
// functions only differ in the flash command they send, and the calls come in
// the same order as the dispatcher's cases.
//

static const u32 nvramReadStart[8] = {
	0xE92D4010, // push {r4, lr}
	0xE24DD008, // sub sp, sp, #8
	0xE3510001, // cmp r1, #1
	0x3A00003E, // bcc end
	0xE20038FF, // and r3, r0, #0xFF0000
	0xE1A03823, // lsr r3, r3, #16
	0xE1CD30B0, // strh r3, [sp]
	0xE2003CFF, // and r3, r0, #0xFF00
};

u32 armCallTarget(const u32* start, u32 i) {
	if ((start[i] >> 24) != 0xEB) {
		return 0xFFFFFFFF;
	}
	s32 offset = start[i] & 0xFFFFFF;
	if (offset & 0x800000) {
		offset -= 0x1000000;
	}
	return i + 2 + offset;
}

// calls gets the position of each call, in WFC_NVRAM_* order
bool findNvramCalls(const u32* start, u32 size, u32 calls[WFC_NVRAM_COUNT]) {
	const u32 len = size/sizeof(u32);

	for (u32 f = 0; f + 0x45 < len; f++) {
		bool match = true;
		for (u32 i = 0; i < 8 && match; i++) {
			match = (start[f+i] == nvramReadStart[i]);
		}
		if (!match) {
			continue;
		}

		// The dispatcher calls read, fast read, page write, page program, page
		// erase and sector erase, each function further back than the last
		for (u32 i = 0; i < len; i++) {
			if (armCallTarget(start, i) != f) {
				continue;
			}
			u32 count = 0;
			u32 last = f + 1;
			for (u32 j = i; j < i + 0x60 && j < len && count < WFC_NVRAM_COUNT; j++) {
				const u32 target = armCallTarget(start, j);
				if (target < last && target + 0x200 > f && target > i) {
					calls[count++] = j;
					last = target;
				}
			}
			if (count == WFC_NVRAM_COUNT) {
				return true;
			}
		}
	}

	return false;
}

//
// Wireless manager, ARM7: WMSP_WlRequest and the OS functions it needs
//

#define ARM_LDR_PC_VENEER	0xE51FF004 // ldr pc, [pc, #-4]

static bool isAutoloadList(const u32* start, u32 i, u32 size, u32 ram) {
	const u32 list = start[i];
	const u32 end = start[i+1];
	const u32 from = start[i+2];
	return list >= ram && end > list && end <= ram + size && (end - list) % 12 == 0 && end - list <= 60 && from >= ram && from < list;
}

// The binary is copied to where it runs in up to a few sections, listed by the
// startup code. Returns the running address of a position in it.
u32 arm7RunAddress(const u32* start, u32 size, u32 ram, u32 pos) {
	const u32 file = ram + pos*sizeof(u32);

	for (u32 i = 0; i + 2 < 0x200/sizeof(u32); i++) {
		if (!isAutoloadList(start, i, size, ram)) {
			continue;
		}
		const u32 list = start[i];
		const u32 end = start[i+1];
		u32 from = start[i+2];
		for (u32 entry = (list - ram)/4; entry < (end - ram)/4; entry += 3) {
			if (file >= from && file < from + start[entry+1]) {
				return start[entry] + (file - from);
			}
			from += start[entry+1];
		}
	}
	return 0;
}

// How much a copy of the wireless code takes, with the section it follows. The
// list has 3 words for each section: address, size, and size of its cleared data.
u32 arm7WirelessCopySize(const u32* start, u32 size, u32 ram) {
	u32 total = 0;

	for (u32 i = 0; i + 2 < 0x200/sizeof(u32); i++) {
		if (!isAutoloadList(start, i, size, ram)) {
			continue;
		}
		for (u32 entry = (start[i] - ram)/4; entry < (start[i+1] - ram)/4; entry += 3) {
			const u32 area = start[entry] >> 24;
			if (area == 0x02 || area == 0x06) {
				total += (start[entry+1] + start[entry+2] + 31) & ~31;
			}
		}
		return total;
	}
	return 0xFFFFFF; // Unknown
}

static u32 veneerTarget(const u32* start, u32 len, u32 call) {
	const u32 veneer = armCallTarget(start, call);
	return (veneer + 1 < len && start[veneer] == ARM_LDR_PC_VENEER) ? start[veneer+1] : 0;
}

bool findWmBridgeGame(const u32* start, u32 size, u32 ram, wmBridgeGame* game, u32* wlRequestPos) {
	const u32 len = size/sizeof(u32);
	bool found = false;

	for (u32 i = 0; i + 32 < len && !found; i++) {
		if (start[i] != 0xE92D4000 // stmfd sp!, {lr}
		 || start[i+1] != 0xE24DD004 // sub sp, sp, #4
		 || start[i+2] != 0xE1A01000 // mov r1, r0
		 || start[i+3] != 0xE59F0064 // ldr r0, =wmspW
		 || start[i+11] != 0xE1D100BE // ldrh r0, [r1, #14]
		 || start[i+14] != 0xE350000E) { // cmp r0, #14
			continue;
		}
		game->wlRequest = arm7RunAddress(start, size, ram, i);
		game->wmspW = start[i+30];
		game->sendMessage = veneerTarget(start, len, i+5);
		game->receiveMessage = veneerTarget(start, len, i+9);
		*wlRequestPos = i;
		found = (start[i+31] == game->wmspW + 0x58);
	}
	if (!found) {
		return false;
	}

	// OS_FreeToHeap comes right before OS_AllocFromHeap
	game->allocFromHeap = 0;
	game->freeToHeap = 0;
	for (u32 i = 0; i + 3 < len; i++) {
		if (start[i] != 0xE2870020 || start[i+1] != 0xE280001F || start[i+2] != 0xE3C0701F) { // Size, header, alignment
			continue;
		}
		u32 func = i;
		for (u32 back = 0; back < 2; back++) {
			do {
				func--;
			} while (func > 0 && i - func < 0x40 && start[func] != 0xE92D40F0); // push {r4-r7, lr}
			if (start[func] != 0xE92D40F0) {
				return false;
			}
			if (back == 0) {
				game->allocFromHeap = arm7RunAddress(start, size, ram, func);
			} else {
				game->freeToHeap = arm7RunAddress(start, size, ram, func);
			}
		}
		break;
	}

	return game->wlRequest && game->sendMessage && game->receiveMessage && game->allocFromHeap && game->freeToHeap;
}
