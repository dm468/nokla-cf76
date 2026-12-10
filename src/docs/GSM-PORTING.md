# GSM-PORTING.md — EL71 GSM on a Nokia KaiOS host: architecture, porting and bring-up

Scope: the GSM part of el71-native — the virtual SIM card, the virtual GSM cell the EL71 firmware camps on, the
bridge to the host phone's own modem (QMI), call audio and SMS — and how to bring it to another host phone (another
Nokia KaiOS model such as a 6300 4G, another Nokia 2780 firmware) or to another Siemens firmware.
It assumes you know the runner (DESIGN.md, README-phone.md). Dates refer to the 2026-12-09 bring-up on a Nokia 2780
(KaiOS 3.1, QM215/SDM439 modem) with EL71 sw45. History and measurements: STATUS.md (entries "GSM, этап 1..3").

## 0. TL;DR

* EL71's own GSM stack (L1 on the ARM, RR/MM/CC/SMS) runs unchanged. It talks to a **fake DSP** inside the runner's
  DSP stub, which serves a **virtual cell** at block level (23-byte L2 blocks, no radio samples, no channel coding).
* The cell's network side (LAPDm, location update, call control, SMS relay, USSD) is gsmnet's `vnet.c`; its "far
  end" is the **modem bridge**: EL71 dials → the host modem dials; host modem rings → EL71 is paged and rings.
* The bridge speaks **QMI over the Qualcomm IPC router** (`AF_MSM_IPC` = 27), the same transport the vendor RIL
  daemon uses. No AT port, no rild socket is needed.
* **Speech never passes through EL71**: the host's voice path (modem vocoder ↔ ADSP ↔ codec) is switched on with the
  audio HAL's own mixer settings and the "hostless" voice PCMs; EL71 only carries signalling.
* The virtual SIM answers the firmware's SIM driver API (HLE hooks); its home network is copied from the host modem,
  so EL71 is "at home" on a cell named after the real operator.

Switches: `--sim`, `--cell`, `--modem` (§6). All off by default.

## 1. Data flow and file map

```
 EL71 firmware (sw45)                       runner (host process on the phone)                  host phone
 ┌──────────────┐  shared RAM F6001000      ┌───────────────────────┐   VnBox mailbox   ┌──────────────┐  QMI   ┌───────┐
 │ MMI / CC / MM│  + COM_STATUS F6000024    │ src/gsm/vdsp.c        │ ◄──────────────► │ src/gsm/     │ ◄────► │ modem │
 │ RR / L2      │ ◄──────────────────────► │  fake DSP + cell       │  (CC events,     │  modem.c     │ IPC    │(MPSS) │
 │ L1 (ARM)     │  pipe-0 commands,         │ src/gsm/vnet.inc      │   SMS TPDUs)     │  voicepath.c │ router └───────┘
 │ SIM driver   │  TPU INT0/INT1 (tpu.c)    │  LAPDm/LU/CC/SMS/USSD │                  │ tools/phone/ │
 └──────┬───────┘                           └───────────────────────┘                  │  voice.sh    │──► ALSA mixer +
        │ HLE slots 284/285                  src/dev/simdd.c → src/gsm/simcard.c        └──────────────┘    PCM 34 (voice)
        └──────────────────────────────────► (GSM 11.11 card core: gsm-sim-fs.c from pmb887x-emu)
```

| file | role |
|---|---|
| `runner/src/gsm/vdsp.c`, `include/vdsp.h` | fake DSP (FC_INIT, CCH_RX/TX, RACH, TCH/F FACCH/SACCH), BCCH/CCCH content, bridge glue (calls, SMS), L1 slot-setter HLE stub |
| `runner/src/gsm/vnet.inc`, `vnbox.h` | network side of the cell (from gsmnet `dspfake/src/vnet.c`, GPL-2.0+) |
| `runner/src/gsm/modem.c`, `include/modem.h` | QMI client: status polling, call control, SMS send/ack, event queue |
| `runner/src/gsm/voicepath.c`, `tools/phone/voice.sh` | host call audio on/off |
| `runner/src/gsm/simcard.c`, `include/simcard.h`, `gsm-sim-fs.c`, `gsm-test-algorithm.c`, `compat/` | virtual GSM 11.11 card |
| `runner/src/dev/simdd.c` | HLE of the firmware's SIM driver API |
| `runner/src/dev/baseband.c` | DSP stub: passes pipe-0 commands and COM_STATUS to vdsp |
| `runner/src/dev/tpu.c` | TPU frame model incl. INT1 and the in-frame counter the L1 checks |
| `runner/tests/test_gsm.c` | card + QMI parser tests |
| `patches/hle.tsv` rows 284–286 | SIM driver hooks, tolerant L1 slot setter |
| `research/B-insn-sites.tsv` rows flagged `gsm-assert-scan` | assert sites of the L1/RR code (svc 2/3) |

## 2. The firmware side (Siemens EL71 sw45)

Everything below is EL71v45-specific; for another Siemens firmware find the equivalents (ghidra + a reference trace,
§2.4) before touching the host side.

### 2.1 SIM driver hooks (hle.tsv)
* `A057966C` SIMDD_PowerOnCard (slot 284), `A0579944` SIMDD_PerformCommand (slot 285), driver state block
  `A8E35D00`, end-of-command routine `A057A230`. Same contract as gsmnet/vsim (it ran on a real EL71). Without
  `--sim` the stubs replay the two replaced instructions and the stock driver runs (empty slot).
* A card without PIN makes the firmware ask "Please confirm switch on" at every start (normal Siemens behaviour;
  OK continues, no answer = switch-off after ~45 s).

### 2.2 DSP interface used by the fake DSP (EL71 L1, mask ROM 0801)
* pipe-0 command word `F600100A` (+ args `100C..1018`), the stub acks with `-cmd`.
* measurements `F6001180..118E`: bit 15 = consumed (the L1 ORs it in). **The L1 accepts a sample only near its AGC
  target** (word >> 2 ≈ 237 ± 48, RF conversion `A0B227D6`); a constant level elsewhere makes RR lose the cell
  (repeated FC_INIT). Keep the word at the target (`0x3B4`).
* FC_INIT (1): busy bits `0x18` in COM_STATUS → FCCH result `10B2..10BA` → SCH result `10C6..10E6`
  (`10E4/10E6` = BSIC/T1/T2/T3' octets; the FN is taken from the L1's own counters `A8EA29D0`).
* CCH_RX (7): busy `0x20` → block `11B6..11CC`, status `11B4`. Idle: channel type in args `1016/1018`; dedicated:
  FN mod 51 in `1006`. CCH_TX (8): uplink block `119A..11B0`. RACH: `1196` = RA, `1190` = 1 (polled per frame).
* TCH/F (9): uplink block `123A..1250` with `1238` = 1 for FACCH; downlink FACCH `1288..129E` + `1286`/`1282`;
  SACCH/T `12A4..12BA` + `12A2`. Serving-cell level `1114` drives the EL71 signal bars (`0x41D` = full).
* Reference for all of it: the real DSP code in pmb887x-emu on qemu's own cell, `-debug-channels log=dsp,io=dsp`
  (one boot + one call; the qemu cell in relay mode without a relay answers calls itself).

### 2.3 Frame timing (TPU) — the fragile part
* INT0 = frame start (also the OS tick), INT1 = in-frame interrupt whose handler `A0984E2E` runs the L1's
  "next-frame actions" (slot `A8EF3F94`, setter `A0A6FD22`).
* The handler checks the TPU counter (INT1 ≤ c ≤ INT1+900, ≥ 2000 afterwards); the frame code wants
  `counter + 100 ≤ next INT1`; the frame-handler end guard (`A0984EEA`) wants the counter ≤ `0x876`. The model
  returns INT1+150 from the INT1 IRQ entry until the next INT0 acknowledge, else a small number.
* When the host delays the runner's main thread (CPU load, ELF autostart, ringtone, memory trim), frame HISRs can run
  back to back and the setter would SExit ("slot set twice").
* Since 2026-12-10 the TPU model delivers frames **in order**: INT0(k) → (the frame code calls the slot setter) →
  INT1(k) → INT0(k+1), each only after the previous one was acknowledged, queued frames 1 ms apart, nothing dropped
  (backlog up to 512 frames = 2.4 s). INT1 waits for the setter at most 3 ms after the INT0 ack (idle frames set no
  slot). Active only while both INT0 and INT1 run with their requests enabled. hle.tsv slot 286 (tolerant setter)
  stays as a logged safety net (`L1 slot set twice`), and should not trigger any more.
* The fake DSP's TCH side (TCH blocks, FACCH, SACCH) steps with the **L1's own frame number**, not its own host
  timer: after a stall the two caught up at different speeds, the SACCH positions drifted, and the L1 dropped the
  call by radio link timeout ~6 s later (§10.8). Calls now survive 0.15/0.5/1.5 s stalls on the PC.

### 2.4 Instruction census
L1/RR code that never ran before (no radio) contains ~1400 Thumb asserts (`svc 2/3` before `blx A0C18BC8/C50/C48`)
missing from the census; on the phone they hit seccomp ("missed svc"). Scan your firmware for the pattern and add the
rows (`tools/mkimage.py` reads `research/B-insn-sites.tsv`).

### 2.5 Another Siemens firmware
Find: SIMDD entry points + state block, the DSP pipe protocol (same family = same layout, verify with a reference
trace), the L1 frame counter struct, the slot setter/INT1 handler, the AGC conversion (target window), the assert
pattern. Then adapt the addresses in `simdd.c`, `vdsp.c` (`L1FN`, slot hook), `tpu.c` comments, hle.tsv.

## 3. The host side — what is phone-specific and how to find it

### 3.1 QMI transport
* Check: `/proc/net/protocols` lists `MSM_IPC` → Qualcomm IPC router socket family 27 (kernels 3.x/4.x msm). Newer
  kernels use `AF_QIPCRTR` (42, qrtr) instead: then port the transport in `modem.c` (lookup via the qrtr control
  service, same QMI messages).
* Service lookup: `ioctl(IPC_ROUTER_IOCTL_LOOKUP_SERVER)` with the service id; **the ioctl number encodes the size of
  the args struct without the result array** (a struct with an embedded array gives "not found").
* Message = QMI SDU without QMUX header: `u8 flags (0 req/2 resp/4 ind), u16 txn, u16 msg id, u16 len, TLVs`.
* Services used: DMS 0x02, NAS 0x03 (0x24 serving system, 0x20 signal, 0x44 PLMN name), WMS 0x05 (0x01 event report,
  0x20 raw send, 0x22 raw read, 0x37 ack), VOICE 0x09 (0x03 ind register, 0x20 dial, 0x21 end, 0x22 answer,
  0x2E call status ind, 0x2F call info), UIM 0x0B (0x2F card status, 0x20 read transparent).
* The vendor RIL (qcrild) is just another client; it keeps running while KaiOS's b2g is stopped.
* Probe first, read-only (a ~300-line static C tool is enough: lookup all services, card status, serving system,
  signal, PLMN name, call list, then 10 s of indications). Mask identities in every log.
* rild sockets: KaiOS 3.x on the 2780 has none (qcrild + HIDL); Android-based KaiOS 2.5 phones (6300 4G) may have
  `/dev/socket/rild*` — QMI still works there and is preferred (no RIL framing, events without b2g).
* AT ports (`/dev/smd*`, `/dev/at_mdm0`) did not answer on the 2780 even with DTR; don't rely on them.

### 3.2 Call audio
* Find the voice use case in `/vendor/etc/audio_platform_info.xml` (`USECASE_VOICEMMODE1_CALL` → PCM device id;
  34 on the 2780) and the mixer paths in the `mixer_paths*.xml` matching the card name in `/proc/asound/cards`:
  `voicemmode1-call` (RX/TX voice mixers), `handset` (earpiece), `handset-mic` (adc1).
* `voicepath.c` opens the playback and capture PCM of that device (hostless: 8 kHz mono S16, period left to the
  driver — fixed small periods fail with EINVAL) and starts them; `voice.sh on|off|status` sets/restores the mixer.
  Adapt the control names to the new codec; restore exactly the defaults of the XML on `off`.
* Launch helpers with posix_spawn, never fork() (a fork of the runner stalls the guest).
* No ACDB calibration is sent (the HAL would): volume/echo may differ from the stock phone.

### 3.3 KaiOS stopped
* `stop b2g` resets the USB gadget: adb over USB drops for 5–30 s — run phone scripts detached (nohup/setsid),
  keep Wi-Fi adb as a fallback, never start an adb server inside a file lock.
* The modem stays online and registered without b2g (checked ≥ 1 min on the 2780); no radio-power request needed.
* With b2g stopped nobody else acks MT SMS or answers calls: the bridge must (SMS acks are sent only after EL71
  took the message).

## 4. Bring-up order (each step with its check)

1. **Probe** (read-only tool): services found; card status (PIN state — never send a PIN), serving system, PLMN name.
2. **Bridge status** (`--modem on,log`): log shows `QMI bridge up`, SIM state, PLMN, dBm, masked IMSI/ICCID.
3. **SIM** (`--sim on,imsi=modem`): EL71 boots without "Insert SIM"; runner log `PowerOnCard … virtual card`,
   APDUs, `home network = the Nokia's`.
4. **Cell camping** (`--cell on`): `FC_INIT #1` ~6 s after boot, CCH_RX blocks, RACH + LU after the switch-on OK, idle
   shows the operator name; stays camped > 2 min (check on the PC first, §7).
5. **MO call** (test number only, `--modem on,calls,allow=<test number>,voice=<path>`): `EL71 dials`, modem states
   4 → 1 → 5 (alerting) → 3 (conversation), `TCH/F on`, `call audio on`, EL71 shows connected, hang-up both ways.
6. **MT call** (the tester calls the host phone; answering needs `,answer`): modem state 2 → paging → SETUP with the
   caller id → EL71 rings → answer/reject mapped back.
7. **SMS** (`,sms`) — first send one SMS from the stock UI (credit, SMSC, operator barring): MO — `EL71 sends an SMS`, `SMS sent (message id …)` → EL71 "sent"; MT — `MT SMS … ack needed`,
   paging, `incoming SMS delivered to EL71`, `acknowledged to the network: delivered`.
8. **USSD** (`,ussd=<safe code>`): `EL71 USSD request`, `USSD request response, TLVs ...`, `USSD to EL71: answer`;
   EL71 shows the text. Use only a free, read-only code (balance).

## 5. SMS and USSD details

### 5.1 SMS — bridge flow
* **MO**: EL71 → CM SERVICE (SMS) → SAPI 3 CP-DATA/RP-DATA → `vnet.inc` holds the RP-ACK (`mo_wait`) and puts the
  SMS-SUBMIT TPDU into the VnBox (`mo[]`). A worker thread (never thread F) sends it with WMS RAW_SEND 0x20:
  TLV 0x01 `{format 6 (GW point-to-point), u16 len, SMSC address + TPDU}`. Response: TLV 0x01 u16 message id; on
  failure 0x10 cause code, 0x11 error class, 0x12 GW cause `{u16 RP cause, u8 TP cause}`.
  Success → RP-ACK, failure → RP-ERROR with the RP cause (else 41). EL71 shows "sent" / "Sending failed! Retry?".
* **SMSC**: what qcrild sends (sniffed): `00` (default SMSC) + TPDU, plus TLV 0x13 = 0. The runner reads the SIM's
  SMSC once (WMS GET_SMSC_ADDRESS 0x34, read-only) and puts it in front; a bare TPDU is refused by this modem
  (QMI error 48) and is only kept as a fallback for other modems. The virtual SIM's own SMSC (EF SMSP) is ignored.
* **MT**: WMS SET_EVENT_REPORT 0x01 (TLV 0x10 = 1) → EVENT_REPORT ind 0x01. Transfer route: TLV 0x11
  `{u8 ack indicator (0 = ack needed), u32 transaction id, u8 format 6, u16 len, data}` where data is a **bare TPDU**;
  TLV 0x15 = SMSC, TLV 0x16 = came over IMS. Stored by the modem ("store and notify"): TLV 0x10 `{storage, u32
  index}` → RAW_READ 0x22 (data = SMSC + TPDU), never deleted. A shape check (`sms_tpdu_is_deliver`) decides
  whether an SMSC is in front.
* **Ack rule**: the network gets WMS SEND_ACK 0x37 — TLV 0x01 `{u32 tid, u8 1 = GW, u8 success}`, on failure
  TLV 0x11 `{RP cause, TP cause}`, and always TLV 0x12 `{IMS flag}` (qcrild sends it) — **only after** EL71 answered:
  RP-ACK → delivered; RP-ERROR or no paging response → not delivered (cause 111), so the SMSC keeps the message and
  retries. Messages are queued (16) and handed to EL71 one at a time.
* Long (concatenated) and UCS2 messages pass through unchanged, segment by segment; status reports as they are.
* WMS routes are only read, never changed; with b2g stopped nobody else acks.

### 5.1a Calls: end causes, DTMF, hold, phonebook
* End causes: the call status indication's TLV 0x14 `{n, {call id, u16 end reason}}` is mapped to a CC cause for
  EL71's DISCONNECT (`qmi_end_reason_cause`: busy 0x86 → 17, no answer 0x88 → 19, rejected 0x89 → 21, unassigned
  0x81 → 1, radio link lost 0x16 → 41, ...); the log names it. Seen on the 2780: 0x19 when this side ended, then
  0x91; 0x91 alone when the far end hung up (so 0x91 maps to 16, although the enum name is "no circuit available").
* DTMF: EL71's START DTMF / STOP DTMF (in-call keypad or "Send DTMF") are acknowledged by the cell and go to the
  modem as VOICE START_CONT_DTMF 0x29 `{call id, digit}` / STOP_CONT_DTMF 0x2A `{call id}`. Digits are not logged.
* Hold / retrieve (EL71 Options → Hold): HOLD/RETRIEVE ACKNOWLEDGE from the cell, VOICE MANAGE_CALLS 0x31 with
  sups type 0x03. Call waiting, a second call and conference are not bridged.
* Phonebook: `--sim ...,adn=modem` reads the real SIM's EF ADN at the virtual card's power-on with UIM READ_RECORD
  0x21 (DF TELECOM 3F00/7F10/6F3A over the card session, else the USIM phonebook 3F00/7FFF/5F3A/4F3A), **read
  only**, and copies records whose number is not on the virtual card yet into empty records (alpha cut to 14 bytes,
  UCS2 kept). It never writes the real SIM.

### 5.1b Signal bars, in-call volume, hands-free
* **Bars**: the idle signal icon reads the firmware's signal-quality cache **A8EA3FF8** (getter A0CE9B04), a
  "-dBm"-like value: 65 = 5 bars, 72 = 4, 82 = 3, 92 = 2, >= 98 = 1 (there is no 0-bar value), 0 = full. The cell's
  measurements never set it (it stays 0 = full bars), so `vdsp.c` writes it every frame from the modem's bars;
  while the modem is not registered (searching, denied) it shows 1 bar. The L1/AGC side is not touched. (RamNet
  power A8EFA574 does not drive the icon; the 1114 level word does not either, §6.) Found by forcing values on the
  PC (`EL71_CELL_SIGQ=N`), with a hint from notes on an earlier EL71 runner.
* **In-call volume**: EL71's speech volume reaches the DSP stub as AFE_REG_UPDATE (pipe 1 cmd 52 {0003 .. .. level}),
  levels 2/5/9/13/17 for the volume dialog's steps, 9 at call start. `voicepath.c` maps it to the codec digital
  volume of the active path (84 = 0 dB, +-3 dB per step): earpiece RX1 76..90, loudspeaker RX3 66..84; voice.sh
  clamps again.
* **Hands-free**: EL71 Options → Handsfree switches its audio path with pipe 1 cmd 37 {0060 8004 0000 0023 xxxx p5}:
  p5 0x0042 = handset, 0x0022 = hands-free (also sent at call start). The bridge then runs `voice.sh route
  speaker|handset` (the HAL's "speaker" path: RX3 ← RX1, SPK; "handset": RX1 → RDAC2 → EAR). A dedicated worker
  thread runs the script (never thread F), in order with call audio on/off.
* `VOICE_DRYRUN=1 sh voice.sh ...` prints the mixer settings instead of setting them (silent checks).

### 5.2 USSD — bridge flow
* **MO**: EL71 → CM SERVICE (SS) → REGISTER {invoke processUnstructuredSS-Request (59), DCS, string} →
  `vnet.inc` decodes it (7-bit / 8-bit / UCS2 → ASCII) → VnBox `uq` (`VNB_UQ_REQ`) → bridge → QMI VOICE
  ORIG_USSD 0x3A, TLV 0x01 `{dcs 1 = ASCII, len, text}`, sent **asynchronously** (the response is the end of the
  session and can take minutes in a menu; a blocking request would hold the QMI request lock).
* **Network's turns** (VOICE IND_REGISTER 0x03 with TLV 0x16 = 1):
  * ORIG_USSD response = the session's final answer: TLV 0x12 USS info `{dcs, len, data}` and TLV 0x16 UTF-16
    `{n, u16 LE[n]}` (seen on the 2780), 0x10 failure cause → `VNB_UA_FINAL` → RELEASE COMPLETE {returnResult 59}.
  * USSD_IND 0x3E, TLV 0x01 = 2 (action required) → `VNB_UA_MENU` → FACILITY {invoke unstructuredSS-Request (60)};
    = 1 (notification) during our request: kept as the answer if the response has none; with no session →
    `VNB_UA_NOTIFY` → FACILITY / network-initiated REGISTER {invoke unstructuredSS-Notify (61)}.
  * USSD_RELEASE_IND 0x3D → `VNB_UA_END` → RELEASE COMPLETE.
* **Menus**: EL71 shows the menu text; the user answers with View → Options → Reply → digits → Send. EL71 sends
  FACILITY {returnResult (string)} → `VNB_UQ_REPLY` → ANSWER_USSD 0x3B. EL71's RELEASE COMPLETE / returnError /
  reject, or a timeout (30 s network, 180 s user) → `VNB_UQ_CANCEL` → CANCEL_USSD 0x3C.
* **Network-initiated**: paging (~28 s), then REGISTER from the network side (TI flag 0); a final text in such a
  session is sent as a notify, and EL71's ack ends it.
* **Encoding to EL71**: GSM 7-bit (DCS 0x0F) when every character is in the default alphabet (up to 182), else
  UCS2 (DCS 0x48, up to 80 characters).
* **24.080 detail that cost a run**: in FACILITY the Facility IE is **mandatory LV (no 0x1C IEI)**; in REGISTER and
  RELEASE COMPLETE it is TLV. With the IEI, EL71 answered with a reject component or cause 96.
* **Safe codes**: live tests only with codes the SIM owner names as free and read-only (balance / info); in menus
  pick only read-only items, else cancel. `--modem ...,ussd=CODE[:CODE]` enforces the list.

## 6. Runner flags and test knobs
* `--sim off|on[,imsi=modem|15 digits][,adn=modem][,iccid=][,msisdn=][,spn=][,pin=][,file=PATH]` — `file=` keeps
  contacts/SMS/LOCI, `adn=modem` copies the real SIM's contacts (read only) into empty records.
* `--cell off|on[,plmn=MCCMNC][,lac=][,ci=][,name=][,loop]` — without `plmn=` the cell follows the modem's network;
  `loop` = no modem, the cell answers every call itself, echoes SMS and plays a pretend USSD network (`*121#` = a
  menu: `1` balance, `2` a Cyrillic second menu, `0` back/exit; `*122#` = a one-frame menu; any other code = a final
  answer) (PC tests).
* `--modem off|on[,calls][,answer][,sms][,ussd|ussd=CODE[:CODE]][,allow=NUMBER][,voice=PATH][,log][,poll=S]` —
  `allow=` restricts outgoing calls and SMS to one test number (never incoming ones), `ussd=` restricts USSD
  requests to the listed codes (menu answers are not filtered).
* Env knobs (tests only): `EL71_CELL_LEVEL` (measurement word), `EL71_CELL_RX114` (serving level word 1114),
  `EL71_CELL_RX114_SWEEP=S:v1,v2,...` (after S s, each value 20 s; 0x041D..0x0402 did not change the bars,
  0x0200 and lower lost the cell), `EL71_CELL_SIGQ=N` (signal icon value, §5.1b), `EL71_CELL_POWER=N` (RamNet
  power byte; no effect on the icon), `EL71_DSPA_CMDLOG=1` (all DSP audio commands: volume / hands-free),
  `EL71_CELL_MT=S` (loop: the cell calls EL71 after S s), `EL71_CELL_USSD_MT=S` (loop: a network-initiated
  USSD menu after S s), `EL71_CELL_STALL_MS` (stall the main thread at CONNECT),
  `EL71_DSP_CMDLOG=N` (log DSP commands), `EL71_TPU_TRACE=1`, `EL71_PMIC_REG05`.

## 7. PC testing (qemu-arm)
`tools/run-pc.sh SCENARIO OUT -- --sim on --cell on,plmn=99999,loop` with an image built from the current
`patches/hle.tsv` (`tools/mkimage.py --out-dir DIR`, run with `IMAGE=DIR/el71-native.bin HLE=<that hle.tsv>`).
Scenario keys: `lsoft` (confirm switch on, New SMS, Options), digits (`long 2` = the digit in a text editor),
`star`, `hash`, `green`, `red`. Expect: FC_INIT #1 ~6 s, LU at
~25 s (after the OK), loop call connects 4 s after dialling, SMS echo arrives ~4 s after sending. Without a modem the
bridge's QMI socket fails cleanly ("no MSM IPC router").

## 8. Known issues
* Stalls longer than the 2.4 s frame backlog still lose frames (logged as `INT0 backlog full`).
* "No network" while the Nokia modem is searching is not shown (the cell stays on the air); the bars drop to 1.
* Call waiting / a second call / conference are not bridged: a second incoming call during a call is ignored by
  the cell (the caller hears ringing until the network gives up). Hold/retrieve of the one call is bridged
  (MANAGE_CALLS sups type 3, not yet tried live).
* "Please confirm switch on" with a PIN-less card (firmware behaviour).
* Manual network search lists the cell as "cc… nc…" when the firmware has no name for that PLMN (the idle name comes
  from MM INFORMATION / EF SPN).
* No ACDB calibration for call audio.

## 9. Safety rules for live tests
* Real calls and SMS cost money and reach real people: only a test number agreed with the phone owner, enforce it
  with `allow=`; hang up yourself; keep calls and messages short.
* Never send PIN/PUK verify/change to the real SIM (wrong attempts lock it), never write NV, network selection, APN,
  WMS routes, or SIM files; never delete messages from modem/SIM storage.
* Read-only QMI queries are fine. Mask IMSI/ICCID/phone numbers in logs; keep them out of committed files.
* Don't stop a running user session; restore KaiOS after any `stop b2g`; test from a temp dir and remove it.

## 10. Debugging journey — how each problem was found

Each entry: symptom → log lines → hypotheses dropped → tools → root cause and fix. Log lines are runner log lines
(`run.log`); `<test number>` stands for the agreed test number.

### 10.1 L1 never searches / camps, then loses the cell
* Symptom: no `vdsp FC_INIT #1` at all; later FC_INIT came but RR repeated it every few seconds (`FC_INIT #2..#n`),
  the idle screen never showed the operator.
* Logs: `EL71_DSP_CMDLOG=200` shows pipe-0 commands; with no measurement words only "idle" commands appear. After the
  first fix: `FC_INIT #n` repeating, CCH_RX counters growing, but no RACH.
* Dropped hypotheses: missing TPU INT1 (needed later, not the cause), SIM/IMSI (LU never started), wrong SCH timing.
* Tools: qemu pmb887x-emu reference trace with `-debug-channels log=dsp,io=dsp` (which DSP words the real DSP
  writes and when), ghidra headless decompile of the measurement consumer (RF conversion `A0B227D6`).
* Root cause: (1) the L1 starts a search only after it has consumed power measurements (`1180..118E`, bit 15 = taken);
  (2) it accepts a level only close to its AGC target (word >> 2 ≈ 237 ± 48); a level from the real network RSSI
  (−125 dBm) was outside and made RR drop the cell.
* Fix: measurement words constant at `0x3B4`; bars via `1114` only (`EL71_CELL_LEVEL`, `EL71_CELL_RX114`).

### 10.2 "slot set twice" SExit at a0a6fd32 (TPU frame interrupts)
* Symptom: EL71 stops with a firmware exit at boot under load, on TCH setup, on incoming ring.
* Logs: `STOP: ... a0a6fd32`, before it `irq` lines with several INT0 in a row; `EL71_TPU_TRACE=1` showed two frame
  HISRs without the INT1 handler between them.
* Dropped hypotheses: INT1 never re-armed (true, fixed, but not the whole story); alternating/gating INT0 vs INT1 in
  the TPU model (broke idle camping, reverted); counter window only (needed: INT1 ≤ c ≤ INT1+900 in the handler,
  `counter + 100 ≤ next INT1` in frame code, small counter at the end guard `A0984EEA`).
* Tools: PC runs with `EL71_CELL_STALL_MS` (forces a main-thread stall at CONNECT), ghidra on `A0984E2E`/`A0A6FD22`.
* Root cause: after a host stall the frame HISRs catch up back to back; the L1's next-frame slot setter asserts when
  the slot is set twice.
* Fix: hle.tsv slot 286 replaces the setter by a tolerant one (newer action wins, logs `L1 slot set twice (#n) ...
  kept going`). Long stalls (≥ ~60 ms) in a call still drop the TCH (§8).

### 10.3 fork() stalls the guest
* Symptom: dialling froze EL71 for ~1 s, then the call dropped; same at `call audio on`.
* Logs: `irq` tick statistics show a gap; `voice` line time vs the previous frame.
* Root cause: `fork()` of a large process copies page tables while the runner's threads wait.
* Fix: `posix_spawn` for `voice.sh` and every helper.

### 10.4 Call sounds like speakerphone, very loud
* Symptom: the call worked but came out of the loudspeaker as well.
* Tools: `tinymix -D 0 SPK`, `tinymix -D 0 'RX3 MIX1 INP1'` during an EL71 session: `Switch` / `RX1`.
* Root cause: the runner's own speaker route (`snd.sh`: RX3 ← RX1, SPK on) stays on; voice RX goes to RX1, so
  earpiece and speaker both play it.
* Fix: `voice.sh on` saves SPK/RX3 state, switches them off; `off` restores. Earpiece at the HAL's handset values.

### 10.5 MT SMS rejected at once ("NOT delivered 0.0 s")
* Logs: `modem MT SMS: 37 bytes, ack needed (tid N)` then `incoming SMS NOT delivered to EL71 (0.0 s)` and
  `sms ack: QMI error 84`.
* Hypothesis dropped: `allow=` filtering the sender (it only applies to outgoing calls/SMS).
* Root cause: transfer-route MT data is a bare TPDU (the SMSC comes separately in TLV 0x15); the bridge stripped
  "SMSC" bytes it took from the first octet, so the DELIVER was cut and vnet refused it.
* Fix: shape check (`sms_tpdu_is_deliver`: OA, DCS, UDL vs length) decides; log `MT SMS: first octet 04, starts like
  a bare DELIVER, via CS/SGs`. Then: `incoming SMS delivered to EL71 (2.1 s)`, `acknowledged to the network:
  delivered`, EL71 "New message received". Messages the network kept from the failed try arrive afterwards.

### 10.6 MO SMS: RP cause 69 (solved: no credit)
* **First check the SIM can send an SMS from the stock UI / has credit.** On 2026-12-09 KaiOS itself could not send
  either: the prepaid balance was empty, and the operator refused with RP cause 69. Checking that first would have
  saved four test runs.
* Symptom: EL71 "Sending failed! Retry?", nothing arrives.
* Logs, per layout tried (all before the top-up):
  * `00` (default SMSC) + TPDU: `SMS not sent: QMI error 54, ... RP cause 69`. The network rejected it.
  * SIM SMSC + TPDU (`SIM SMSC: 12 digits, type 145`): the same, RP cause 69.
  * the same + SMS-on-IMS TLV 0x13 = 1: `QMI error 70`.
  * bare TPDU: `QMI error 48`. The modem refuses it, so SMSC + TPDU is the right layout.
* Hypotheses dropped: SMSC handling, TPDU layout, IMS domain. None were the cause.
* Tool: a passive sniff of qcrild while KaiOS sent one SMS. It used a small static ptrace tool that seizes all
  qcrild/imsqmidaemon threads and logs the QMI SDUs at sendto/sendmsg entry and recvfrom/recvmsg/read exit, with
  SDU shape `len == 7 + u16 at [5]`. No strace was on the phone. The tool is read-only, and exiting detaches it.
  Before you trust an empty capture, check that the tool sees traffic at all, for example NAS 0x43/0x44 polls.
* What qcrild does: RAW_SEND TLV 0x01 `{06, len, 00 + TPDU}` plus TLV 0x13 = 0, with response message id. For MT,
  its transfer-route ind carries data as a bare TPDU and TLV 0x15 = SMSC; SEND_ACK is `01 {tid, 01, 01}` plus
  `12 {00}` (the IMS flag is always present).
* Fix: SMSC + TPDU first, as qcrild sends it, with the bare TPDU as a fallback; the ack always carries TLV 0x12.
  After the top-up: `SMS sent (message id 6, SMSC + TPDU)` and `SMS from EL71: sent (cause 0) -> RP-ACK`, and the
  message arrived.

### 10.7 USSD menus rejected by EL71
* Symptom (PC loop): the final-answer path worked, but every menu made EL71 answer at once.
* Logs (`cell U` / `cell +` lines print whole SS messages): with a long menu,
  `cell U 0b aa 1c 08 a4 06 02 01 05 80 01 00` (RELEASE COMPLETE with a reject: general problem, unrecognized
  component); with a one-frame menu, `cell U 0b aa 08 02 e0 e0` (cause 96, invalid mandatory information).
* Dropped hypotheses: invoke id clash with EL71's own invoke (changed it, same reject), LAPDm segmentation (a
  one-frame message failed too, only differently).
* Root cause: in the FACILITY message the Facility IE is mandatory LV; the cell sent it as TLV (with the 0x1C IEI),
  so EL71 read 0x1C as the length.
* Fix: no IEI in FACILITY (both directions); menus, menu replies (including a Cyrillic second menu), cancel, and
  network-initiated menus then worked on the PC.
* Also found: on the SDCCH the L1 reads no CCCH blocks, so the cell's poll (USSD turns, timeouts) never ran during a
  USSD session. `vdsp.c` now runs it from the SDCCH block when no CCCH block did.
* Live (2026-12-09): two free balance/info codes gave final answers (150 and 32 characters); the modem answered
  ORIG_USSD with TLV 0x12 (USS info) and 0x16 (UTF-16), then a USSD release indication.

### 10.8 Calls dropped ~6 s after a host stall (frames in order, TCH on the L1 clock)
* Symptom: on the phone, calls dropped when thread F stalled (memory trim, ringtone, ELF start); on the PC the same
  with `EL71_CELL_STALL_MS=150` (stall at CONNECT): `TCH/F off (L1 back to control channels)`, `cell E 03` ~5.7 s
  after the stall; a firmware warning `svc 3 ... at a0b1dda4` (an L1 queue count > 2) right after it.
* Tools: unit test `tpu_frames_in_order_after_stall` (host-side guest model, 0.5 s stall, checks INT0/INT1
  alternation and "slot set twice"; it fails with the ordering switched off), PC loop calls with
  `EL71_CELL_STALL_MS` = 150 / 500 / 1500, the tpu fini line (`order: INT1 waited ..., resyncs ...`).
* Step 1: INT0 and INT1 had separate backlogs and catch-up timers, so after a stall they reached the guest in any
  order (two frame handlers in a row = "slot set twice"); the backlog cap (64) also dropped frames. Fix: ordered
  delivery (§2.3), backlog 512. The slot assert stopped, but the call still dropped.
* Step 2: the fake DSP's per-frame TCH work ran on its own 4.615 ms host timer. After a stall that timer caught up
  in a burst while the L1's frames came 2 ms apart, so SACCH blocks were offered at positions the L1 did not read;
  no SACCH decoded → radio link timeout. Fix: step the TCH side by the L1 frame number (`l1_fn()` delta).
* Result: PC loop calls survive 150 ms, 0.5 s and 1.5 s stalls, no `slot set twice`, `dropped 0`.

### 10.9 Signal bars, volume and hands-free: finding the firmware's signals
* Bars: the L1 level route failed: the 1114 sweep did not move the bars, and low values lost the cell. The RamNet
  power byte (`peek A8EFA560 32` in a PC scenario) did not drive the icon either. Notes from an earlier EL71 runner
  pointed to a signal-quality cache; `peek` showed it at 0 on our cell, which is why the bars were always full.
  Forcing it on the PC (`EL71_CELL_SIGQ` = 100 / 85 / 70 / 120) gave 1 / 3 / 4 / 1 bars.
* Volume / hands-free: a PC loop call with `EL71_DSPA_CMDLOG=1` and `log MARK-...` lines in the scenario around the
  key presses and Options → Handsfree; diffing the commands gave cmd 52 (level) and cmd 37 p5 (0x42 / 0x22).
  Note: in EL71 the volume dialog keeps the side keys only briefly; nav up/down change the level inside it.
