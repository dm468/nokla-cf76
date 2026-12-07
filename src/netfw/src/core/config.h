#pragma once

/*
 * Bluetooth address of the host adapter in the usual printed byte order.
 * Replace this value before running the PoC. All-zero disables the connect
 * attempt deliberately, so a typo cannot target an unrelated nearby device.
 */
/* PC Bluetooth adapter (printed order); the real one comes from BTPAN.bcfg. */

#ifndef BT_PANU_HOST_BDADDR
#define BT_PANU_HOST_BDADDR {0, 0, 0, 0, 0, 0}
#endif

/*
 * Address acquisition. With DHCP enabled the phone sends DISCOVER/REQUEST on
 * connect and registers the ENIP driver with the leased IP; if no server answers
 * (BT_PAN_DHCP_MAX_TRIES retransmits) it falls back to the static BT_PAN_LOCAL_IPV4
 * below - the original, device-verified path. nap.sh must run a DHCP server on pan0.
 */
#ifndef BT_PAN_USE_DHCP
#define BT_PAN_USE_DHCP 1
#endif

#define BT_PAN_DHCP_RETX_TICKS (216u * 2u) /* ~2 s between retransmits */
#define BT_PAN_DHCP_MAX_TRIES 4u

#define BT_PAN_LOCAL_IPV4 {192, 168, 7, 2}
#define BT_PAN_PEER_IPV4 {192, 168, 7, 1}
/* DNS without DHCP (S65 stock MTU): the same servers nap.sh hands out; DHCP replaces them.
 * Without these the resolver has no server and apps never send a packet (D73 trace). */
#define BT_PAN_DNS1_IPV4 {8, 8, 8, 8}
#define BT_PAN_DNS2_IPV4 {1, 1, 1, 1}
/* LMAN bearer of our own context (LMAN_AllocContext). S65's takes only 0..3 and asserts on
 * anything else (8 contexts of 8 bytes; the firmware itself uses 1 = GPRS). */
#define BT_PAN_BEARER_ID 4
/* ENIP driver bearer. 1 = GPRS: LMAN only reuses bearer-1 contexts for apps, and a socket picks
 * the driver whose (bearer, iface) equals its context's. No SIM, so no real GPRS driver to clash
 * with; with a SIM a real PDP on iface 1 could. 4 = ARMenian Developer's PoC (apps never routed). */
#define BT_PAN_DRIVER_BEARER 1
/* GBS message id as the receiver sees it: S65 (SGOLD) keeps only the low 10 bits (0x6B51 arrives
 * as 0x351, seen on the phone), so every compare goes through this. */
#define GBS_MSG_ID(m) ((unsigned)(m) & 0xffffu)

#define BT_PAN_IFACE_INDEX 1
/* MTU told to the phone's stack. The TCP receive window does NOT depend on it (D24-D128 used
 * 3000 on the guess "window = 2*MTU"; EL71 window = 0.9 * socket RX account - 1500, see
 * bt_pan_netif.c). The MTU sets the MSS ENIP offers (MTU - 40), and ENIP advertises a zero window
 * while its window is below that MSS (A0A67FFA): MSS 2960 turned every partly filled 3000 window
 * into 0. Real packets stay <= 1500 (send_ipv4 drops anything bigger), so 1500 from D129. */
#define BT_PAN_MTU 1500u
/* EL71: TCP RX account limit for normal sockets (stock 5000 -> window 3000). D129 12000 -> 9300;
 * D137 20000 -> 16500, the firmware's own "big" socket value (slots 0x1F-0x22). Throughput per
 * stream <= window / RTT: 9300 at an internet RTT of 0.2-0.3 s is the ~40 KB/s ceiling seen with
 * a 320k radio. Must stay < 65535 (window and A097BF5C free are u16). Data sits in ENIP1_HEAP
 * (flash table A12E1E74: 0x4CD34 = 307 KB), not ours. */
#define BT_PAN_EL71_RX_LIMIT 20000u

/* Bluetooth PAN requires an L2CAP MTU of at least 1691 bytes. */
#define BT_PANU_RX_MTU BT_BNEP_MIN_MTU

#define BT_PANU_TX_MTU BT_BNEP_MIN_MTU
