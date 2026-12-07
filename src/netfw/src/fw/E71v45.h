/* bt-pan-fw firmware addresses: BenQ-Siemens E71 sw45 (flashes/E71v45.bin), found from the EL71v45
 * ones (code matched 48-128 bytes with BL offsets masked, data by the code that loads it; see
 * REPORT.txt). Only #define NAME 0x... lines: tools/mkvkp.py reads this file too. Odd = Thumb. */
#define FW_CODE_BASE 0xA1AA0000u        /* our flash part (FF in stock up to A1AAFFFF) */
#define FW_IDLE_DESC 0xA084B694u        /* idle CSM_DESC ("Mridleui_idle_csm"), word 0 = onMessage */
#define FW_IDLE_ONMSG 0xA066D6A9u       /* its stock onMessage */
#define FW_LGP_EXISTS 0xA095D70Cu       /* ARM: dynamic LGP id registered? */
#define FW_LGP_ADD_WS 0xA095D468u       /* ARM: register a copy of a WS under an LGP id */
#define FW_ML_MENU_DESC 0xA086BF58u     /* MENU_DESC of the multi-line menu builder FUN_a06f2016 */
#define FW_REG_SLOT 0xA096CC71u         /* LMAN socket registration: find-or-take slot */
#define FW_REG_FILL 0xA096D673u         /* ... fill it */
#define FW_ENIP_ALLOC 0xA09716E5u       /* ENIP_PacketAlloc (library 46A): checks the library matches */
#define FW_ENIP_USED 0xA8E9EFACu        /* ENIP bytes in use per account (u32) */
#define FW_ENIP_LIMITS 0xA8E9F068u      /* ENIP limit per account (u32) */
#define FW_BT_LOOKUP 0xA0BE5B9Cu        /* emulator test build only: device options from a device record */
/* E71 port 2026-11-19 (REPORT.txt "E71 port"): */
#define FW_CODE_END 0xA12F0000u         /* firmware code below (stock data ends A12EDB27, FF from A12F0000 on) */
#define FW_REG_RESET 0xA096CB99u        /* LMAN socket registration: reset a slot to free (EL71 FUN_a097691c) */
#define FW_ML_BUILD 0xA06F2017u         /* the settings-menu builder FUN_a06f2016 (EL71 FUN_a06ff67a, same 200 bytes) */
#define FW_CONN_HDR 0xA0889EB8u         /* Settings > Connectivity's HEADER_DESC (rectangle, icon, LGP 0x549) */
#define FW_GBS_GROUPS 0xA8DF62CCu       /* debug log: GBS process groups, group id g = word at +8 + g * 4 (FUN_a0095128) */
#define FW_HEAP_STATS 0xA8DF4008u       /* emulator test build only (no E71 emulator): malloc's counters */
