/* bt-pan-fw firmware addresses: Siemens S75 sw52 (flashes/S75v52.bin, NewSGOLD without ELKA, 132x176), found
 * from the EL71v45 ones (code compared with BL / literal offsets masked, data by the code that loads it and
 * by content; see REPORT.txt "S75 port", bt-pan/S75-PORT.txt). Only #define NAME 0x... lines: tools/mkvkp.py
 * reads this file too. Odd = Thumb. */
#define FW_CODE_BASE 0xA1600000u        /* our flash part (FF in stock A13C0000-A163FFFF; patches end ~A1563000) */
#define FW_CODE_END 0xA13C0000u         /* firmware code below (stock ends A13BF56C, FF from A13C0000 on) */
#define FW_IDLE_DESC 0xA042E510u        /* idle CSM_DESC (after its name "Mridleui_idle_csm"), word 0 = onMessage */
#define FW_IDLE_ONMSG 0xA02FF451u       /* its stock onMessage */
#define FW_LGP_EXISTS 0xA09862E8u       /* ARM: dynamic LGP id registered? (EL71 A0967490, 256 bytes equal) */
#define FW_LGP_ADD_WS 0xA0986044u       /* ARM: register a copy of a WS under an LGP id (EL71 A09671EC) */
#define FW_ML_MENU_DESC 0xA0438A58u     /* MENU_DESC of the multi-line menu builder FUN_a0335e4e (pool A0335F54 + 4) */
#define FW_REG_SLOT 0xA0994601u         /* LMAN socket registration: find-or-take slot (EL71 FUN_a09769f4) */
#define FW_REG_FILL 0xA0995003u         /* ... fill it (EL71 FUN_a09773f6) */
#define FW_REG_RESET 0xA0994529u        /* ... reset a slot to free (EL71 FUN_a097691c) */
#define FW_ENIP_ALLOC 0xA0999073u       /* ENIP_PacketAlloc (library 46A): checks the library matches */
#define FW_ENIP_USED 0xA8DC7F04u        /* ENIP bytes in use per account (u32) */
#define FW_ENIP_LIMITS 0xA8DC8010u      /* ENIP limit per account (u32) */
#define FW_ENIP_RX_END 0x1Bu            /* normal socket RX accounts 7..0x1A (EL71 ..0x12): 20 sockets */
#define FW_ENIP_BIG_RX 0x2Fu            /* big socket RX accounts 0x2F.. (EL71 0x1F) */
#define FW_ENIP_BIG_RX_END 0x35u        /* .. 0x34 (EL71 0x22) */
#define FW_ML_BUILD 0xA0335E4Fu         /* the settings-menu builder FUN_a0335e4e (EL71 FUN_a06ff67a, same 200 bytes) */
#define FW_CONN_HDR 0xA04415B4u         /* Settings > Connectivity's HEADER_DESC (rect 0,0,0x83,0x15, icon, LGP 0x549) */
#define FW_GBS_GROUPS 0xA8D37F38u       /* debug log: GBS process groups, group id g = word at +8 + g * 4 (GBS_GetProcGroup A0097A5C) */
#define FW_JAVA_MSG 0x6240u             /* NAP selector messages (EL71 6245 / 6246 / 6240): Java select (A09F561C) */
#define FW_JAVA_CTX_MSG 0x6241u         /* Java's message with the context (A09F56C0) */
#define FW_HTTP_MSG 0x623Bu             /* HTTP_DOWNLOAD select (A0A9ADA8) */
