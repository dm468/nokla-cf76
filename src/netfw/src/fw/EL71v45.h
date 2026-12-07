/* bt-pan-fw firmware addresses: BenQ-Siemens EL71 sw45 (flashes/EL71v45.bin). Only #define NAME 0x...
 * lines: tools/mkvkp.py reads this file too. Odd = Thumb. */
#define FW_CODE_BASE 0xA1AA0000u        /* our flash part (FF in stock up to A1AAFFFF) */
#define FW_CODE_END 0xA1300000u         /* firmware code below (patches from A1300000 on) */
#define FW_IDLE_DESC 0xA0853F94u        /* idle CSM_DESC ("Mridleui_idle_csm"), word 0 = onMessage */
#define FW_IDLE_ONMSG 0xA066F9D3u       /* its stock onMessage */
#define FW_LGP_EXISTS 0xA0967490u       /* ARM: dynamic LGP id registered? */
#define FW_LGP_ADD_WS 0xA09671ECu       /* ARM: register a copy of a WS under an LGP id */
#define FW_ML_MENU_DESC 0xA0876350u     /* MENU_DESC of the multi-line menu builder FUN_a06ff67a */
#define FW_REG_SLOT 0xA09769F5u         /* LMAN socket registration: find-or-take slot (FUN_a09769f4) */
#define FW_REG_FILL 0xA09773F7u         /* ... fill it (FUN_a09773f6) */
#define FW_ENIP_ALLOC 0xA097B469u       /* ENIP_PacketAlloc (library 46A): checks the library matches */
#define FW_ENIP_USED 0xA8E9EC98u        /* ENIP bytes in use per account (u32) */
#define FW_ENIP_LIMITS 0xA8E9ED54u      /* ENIP limit per account (u32) */
#define FW_BT_LOOKUP 0xA0BF1DE8u        /* emulator test build only: device options from a device record */
#define FW_REG_RESET 0xA097691Du        /* LMAN socket registration: reset a slot to free (FUN_a097691c) */
#define FW_HEAP_STATS 0xA8DF3E94u       /* emulator test build only: malloc's counters (+30 bytes, +38 blocks) */
#define FW_ML_BUILD 0xA06FF67Bu         /* the settings-menu builder FUN_a06ff67a (hdr, items, user, onclose, n, cursor, flags, excl) */
#define FW_CONN_HDR 0xA0893724u         /* Settings > Connectivity's HEADER_DESC (rectangle, icon, LGP) */
#define FW_GBS_GROUPS 0xA8DF6158u       /* debug log: GBS process groups, group id g = word at +8 + g * 4 (FUN_a0095128) */
