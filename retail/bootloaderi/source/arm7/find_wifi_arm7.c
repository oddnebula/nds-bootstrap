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
// Where the ARM7 binary runs
//

#define ARM_LDR_PC_VENEER	0xE51FF004 // ldr pc, [pc, #-4]

static bool isAutoloadList(const u32* start, u32 i, u32 size, u32 ram) {
	const u32 list = start[i];
	const u32 end = start[i+1];
	const u32 from = start[i+2];
	if (list < ram || end <= list || end > ram + size || (list & 3) || (end - list) % 12 != 0 || end - list > 60 || from < ram || from >= list) {
		return false;
	}

	// The sections are right before it
	u32 total = 0;
	for (u32 entry = (list - ram)/4; entry < (end - ram)/4; entry += 3) {
		if (start[entry+1] > size) {
			return false;
		}
		total += start[entry+1];
	}
	return total <= list - from;
}

// The binary is copied to where it runs in up to a few sections, listed by the
// startup code. Returns the position of the pointers to that list, or 0.
static u32 findAutoloadList(const u32* start, u32 size, u32 ram) {
	for (u32 i = 1; i + 2 < 0x800/sizeof(u32); i++) {
		if (isAutoloadList(start, i, size, ram)) {
			return i;
		}
	}
	return 0;
}

// Returns the running address of a position in the binary
u32 arm7RunAddress(const u32* start, u32 size, u32 ram, u32 pos) {
	const u32 file = ram + pos*sizeof(u32);
	const u32 i = findAutoloadList(start, size, ram);
	if (i == 0) {
		return 0;
	}

	u32 from = start[i+2];
	for (u32 entry = (start[i] - ram)/4; entry < (start[i+1] - ram)/4; entry += 3) {
		if (file >= from && file < from + start[entry+1]) {
			return start[entry] + (file - from);
		}
		from += start[entry+1];
	}
	return 0;
}

// The other way around. 0 if nothing in the binary runs there.
static u32 arm7FilePosition(const u32* start, u32 size, u32 ram, u32 addr) {
	const u32 i = findAutoloadList(start, size, ram);
	if (i == 0) {
		return 0;
	}

	u32 from = start[i+2];
	for (u32 entry = (start[i] - ram)/4; entry < (start[i+1] - ram)/4; entry += 3) {
		if (addr >= start[entry] && addr < start[entry] + start[entry+1]) {
			return (from - ram + (addr - start[entry]))/sizeof(u32);
		}
		from += start[entry+1];
	}
	return 0;
}

// Where a bl or b goes, at its running address. Depending on the SDK, the code it
// calls is in the same section, in another one within reach, or behind a veneer.
u32 armCallTarget(const u32* start, u32 size, u32 ram, u32 pos) {
	const u32 from = arm7RunAddress(start, size, ram, pos);
	if (from == 0 || (start[pos] & 0x0E000000) != 0x0A000000) {
		return 0;
	}
	s32 offset = start[pos] & 0xFFFFFF;
	if (offset & 0x800000) {
		offset -= 0x1000000;
	}
	const u32 target = from + 8 + offset*4;
	const u32 targetPos = arm7FilePosition(start, size, ram, target);
	if (targetPos == 0) {
		return 0;
	}
	return (start[targetPos] == ARM_LDR_PC_VENEER) ? start[targetPos+1] : target;
}

static inline bool isBl(u32 instr) {
	return (instr >> 24) == 0xEB;
}

// The next bl in a few instructions from pos, or 0
static u32 nextBl(const u32* start, u32 len, u32 pos, u32 count) {
	for (; count > 0 && pos < len; pos++, count--) {
		if (isBl(start[pos])) {
			return pos;
		}
	}
	return 0;
}

//
// Flash dispatcher, ARM7 (NVRAM_ExecuteProcess)
//
// Games reach the DS connection settings through one function, with a jump table
// for the commands 0x20 to 0x2D:
//   sub   r0, r0, #0x20
//   cmp   r0, #0xD
//   addls pc, pc, r0, lsl #2
//   b     default
// Commands 0x23 to 0x28 each check the chip first, and then call the flash
// function. This finds those six calls.
//

// calls gets the position of each call, in WFC_NVRAM_* order
bool findNvramCalls(const u32* start, u32 size, u32 ram, u32 calls[WFC_NVRAM_COUNT]) {
	const u32 len = size/sizeof(u32);

	for (u32 i = 1; i + 0x100 < len; i++) {
		const u32 reg = start[i] & 0xF; // The same in all three
		if ((start[i] & ~0xF) != 0x908FF100 || (start[i-1] & 0xFFF0FFFF) != 0xE350000D || ((start[i-1] >> 16) & 0xF) != reg) {
			continue;
		}
		bool fromCommand = false;
		for (u32 j = 2; j < 6 && j <= i; j++) {
			fromCommand |= ((start[i-j] & 0xFFF00FFF) == 0xE2400020);
		}
		if (!fromCommand) {
			continue;
		}

		u32 count = 0;
		for (; count < WFC_NVRAM_COUNT; count++) {
			const u32 entry = i + 2 + 3 + count;
			if ((start[entry] >> 24) != 0xEA) {
				break;
			}
			// The table and the cases are in one function
			const u32 pos = entry + 2 + (start[entry] & 0xFFFFFF);
			const u32 check = (pos < i + 0x100) ? nextBl(start, len, pos, 3) : 0;
			if (check == 0) {
				break;
			}
			// bne to where the function gets called
			u32 call = 0;
			for (u32 j = check + 1; j < check + 4; j++) {
				if ((start[j] >> 24) == 0x1A) {
					call = nextBl(start, len, j + 2 + (start[j] & 0xFFFFFF), 8);
					break;
				}
			}
			if (call == 0 || armCallTarget(start, size, ram, call) == 0) {
				break;
			}
			calls[count] = call;
		}
		if (count == WFC_NVRAM_COUNT) {
			return true;
		}
	}

	return false;
}

//
// Wireless manager, ARM7: WMSP_WlRequest and the OS functions it needs
//
// It sends the request to the old radio's driver, waits for the reply, and stops
// if the radio is broken. The end of it is the same in every SDK checked so far:
//   ldrh  r0, [r1, #14]
//   add   r0, r1, r0, lsl #1
//   ldrh  r0, [r0, #20]
//   cmp   r0, #14
//

static u32 pcLiteral(const u32* start, u32 len, u32 pos) {
	if ((start[pos] & 0xFFFFF000) != 0xE59F0000) { // ldr r0, [pc, #imm]
		return 0;
	}
	const u32 lit = pos + 2 + (start[pos] & 0xFFF)/sizeof(u32);
	return (lit < len) ? start[lit] : 0;
}

static bool findWlRequest(const u32* start, u32 size, u32 ram, wmBridgeGame* game, u32* wlRequestPos) {
	const u32 len = size/sizeof(u32);

	for (u32 i = 12; i + 4 < len; i++) {
		if (start[i] != 0xE1D100BE || start[i+1] != 0xE0810080 || start[i+2] != 0xE1D001B4 || start[i+3] != 0xE350000E) {
			continue;
		}

		u32 func = i - 1;
		while (func > i - 12 && (start[func] & 0xFFFF4000) != 0xE92D4000) { // push {..., lr}
			func--;
		}
		if ((start[func] & 0xFFFF4000) != 0xE92D4000) {
			continue;
		}
		// The first two instructions get moved, so they can't depend on where they are
		if ((start[func+1] & 0xFFFFFF00) != 0xE24DD000 // sub sp, sp, #imm
		 && (start[func+1] & 0xFFFF0FF0) != 0xE1A00000) { // mov rN, rM
			continue;
		}

		const u32 send = nextBl(start, len, func, i - func);
		const u32 receive = send ? nextBl(start, len, send + 1, i - send - 1) : 0;
		if (receive == 0) {
			continue;
		}
		u32 requestQueue = 0;
		u32 replyQueue = 0;
		for (u32 j = func; j < receive; j++) {
			const u32 lit = pcLiteral(start, len, j);
			if (lit != 0) {
				*((j < send) ? &requestQueue : &replyQueue) = lit;
			}
		}
		if (requestQueue == 0 || replyQueue != requestQueue + 0x58) {
			continue;
		}

		game->wlRequest = arm7RunAddress(start, size, ram, func);
		game->wmspW = requestQueue;
		game->sendMessage = armCallTarget(start, size, ram, send);
		game->receiveMessage = armCallTarget(start, size, ram, receive);
		game->wlRequestStart[0] = start[func];
		game->wlRequestStart[1] = start[func+1];
		game->wlRequestStart[2] = ARM_LDR_PC_VENEER;
		game->wlRequestStart[3] = game->wlRequest + 8;
		*wlRequestPos = func;
		return true;
	}
	return false;
}

// The wireless manager's messages are from a heap kept in its work area. It frees
// them in one place, and also makes one of 64 bytes itself:
//   ldr   r0, [rN, #0x544]
//   ldr   r1, [rN, #0x548]
//   mov   r2, #64, or mov r2, rM to free
//   bl    OS_AllocFromHeap or OS_FreeToHeap
// The order of the first three differs.
static void findHeapFunctions(const u32* start, u32 size, u32 ram, wmBridgeGame* game) {
	const u32 len = size/sizeof(u32);
	game->allocFromHeap = 0;
	game->freeToHeap = 0;

	for (u32 i = 4; i < len; i++) {
		if (!isBl(start[i])) {
			continue;
		}
		bool id = false;
		bool heap = false;
		bool alloc = false;
		bool free = false;
		for (u32 j = i - 4; j < i; j++) {
			if (isBl(start[j])) {
				id = heap = alloc = free = false;
			}
			id |= ((start[j] & 0xFFF0FFFF) == 0xE5900544);
			heap |= ((start[j] & 0xFFF0FFFF) == 0xE5901548);
			alloc |= (start[j] == 0xE3A02040);
			free |= ((start[j] & 0xFFFFFFF0) == 0xE1A02000);
		}
		if (!id || !heap) {
			continue;
		}
		if (alloc && !game->allocFromHeap) {
			game->allocFromHeap = armCallTarget(start, size, ram, i);
		} else if (free && !game->freeToHeap) {
			game->freeToHeap = armCallTarget(start, size, ram, i);
		}
	}
}

bool findWmBridgeGame(const u32* start, u32 size, u32 ram, wmBridgeGame* game, u32* wlRequestPos) {
	if (!findWlRequest(start, size, ram, game, wlRequestPos)) {
		return false;
	}
	findHeapFunctions(start, size, ram, game);
	return game->wlRequest && game->sendMessage && game->receiveMessage && game->allocFromHeap && game->freeToHeap;
}
