/* bootmode.h — "Режим прошивки" (flash mode): el71run --bootmode[=PORT] starts like a real EL71 entering the boot ROM
 * serial boot on USART0 (the data-cable connector) instead of booting the firmware, so that siepatcher
 * (-emulator, through tools/el71-flash.sh) or V_Klay (VirtualBox COM port) can upload the Chaos loader and read /
 * write the flash = the working copy (--flash-work, default IMAGE.work).
 *
 * Wire protocol = what pmb887x-emu's BROM + bsp/boot/chaos_x85.S send over its serial socket, byte for byte:
 *   BROM (dump EL71v45-BROM-00400000 at 004005E8..00400624):  host "AT" (autobaud) -> 0xC0 (NewSGOLD);
 *     0x30, u16 len LE, len bytes, xor -> 0xC1 (accepted; loader starts) or 0x1C (checksum error, waits again)
 *   Chaos loader: 0xA5; waits for 'A' ('.' = keep-alive) -> 'R'; then commands
 *     'A' -> 'R'   'H' n -> 'h', then 'A' at the new speed -> 'H'   'I' -> 128-byte info block (model, maker,
 *     IMEI, hash from the flash header, base A0000000, CFI 0020:8819, 1 region 256 x 256 KB)
 *     'R' addr32 len32 (big endian) -> data, 'O','K', xor, 0x00
 *     'F' addr32 len32 data xor -> 01 01 (erase start) 02 02 (erased) 03 03 (written) sum16 LE 'O' 'K';
 *         errors BB BB (checksum), FF FF (crosses a 256 KB block / not flash)
 *     'T' addr len -> 0xFF all erased / 0x00;   'C' addr len -> CRC32 (Chaos table, init ~0, no final xor), 4 bytes LE
 *     'Q' quit (no answer; session over).  Addresses >= 0x10000000 get +0x10000000 like the loader (A0.. -> B0..).
 * The BROM and the loader are high-level emulated in C (the real ones are bare-metal privileged code: mode
 * switches, cp15, polling the UART per byte through MMIO traps = ~10 KB/s at best); the loader image the host
 * sends is checked (Chaos signature) and logged with its size and checksum.  Reads and writes go through the
 * ORIGINAL VIEW of the working copy (flashview.h): the host sees a normal EL71 fullflash; writes keep the runner's
 * own image patches and are checked for svc/msr/mrs/cp15 at the next normal start.
 *
 * Transport: TCP 127.0.0.1:PORT (default $EL71_CABLE, else 2771), one connection at a time = the data cable.  Like a
 * real EL71 the phone is OFF at first: bytes from the PC go nowhere until the EL71 power key is pressed — the GREEN
 * key of the Nokia (EL71_BOOT_KEY=green|red|ok|auto|CODE; auto = no key, every connection starts at the BROM) or
 * SIGUSR2 (tools/el71-flash.sh poweron); then the BROM answers the next "AT".  The power key during a session =
 * restart into the BROM; SIGUSR1 = power off.  After 'Q' (the loader quits: watchdog reset) or a PC disconnect the
 * EL71 is off again; the runner never closes the TCP connection itself (VirtualBox's tcpclient COM port connects
 * only once), a new connection is accepted after a disconnect.  V_Klay's 'U'+4 (authorization, no answer), 0xF1
 * and 'Z' are accepted.  Wire trace: every byte exchanged ("wire" lines in the log: direction, pause, length,
 * bytes), EL71_BOOT_TRACE=0 off, EL71_BOOT_TRACE_MAX (default 4 MB of text).  Status screen with --fb (own simple
 * drawing on fb0: power state, what to press, state, bytes read/written); keys with --evdev: "back" or red held 1 s
 * leaves the flash mode (runner exit 0 -> KaiOS; between bytes, never inside a block write).  Without --fb:
 * EL71_BOOT_RAW=FILE writes the status screen as raw RGB565 240x320 (tests). */
#pragma once
#include "el71.h"

extern const char *bootmode_opt;   /* --bootmode[=PORT]: NULL = normal start */
/* runs the flash mode until the exit key / SIGINT; never returns */
NORETURN void bootmode_run(const char *work, const char *patches_bin);
