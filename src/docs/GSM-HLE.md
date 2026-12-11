# GSM-HLE.md — cutting EL71's GSM protocol stack: where the boundary is, and what to build

Phase 1 of the "GSM rewrite" task (2026-12-11). The goal: stop running L1, the TPU frame machinery and the fake
cell; answer the firmware's requests straight from the Nokia modem (QMI); bring the GSM part of the idle CPU close to
zero and make calls and SMS reliable. This document records what the firmware does at each candidate boundary
(measured, not guessed), gives a verdict and a plan.

Background: `docs/GSM-PORTING.md` (the current design: stock stack + block-level fake DSP/cell `vdsp.c`/`vnet.inc` +
QMI bridge `modem.c`).

## 0. Verdict (short)

* **The cut at the MMI ↔ protocol-stack boundary (the requested target design) is not recommended.** In GBS messages
  the boundary is very narrow (§3: the MMI sends 4–6 kinds of tiny messages to the "MSM" managers). But all the data
  behind those messages lives in the MSM's **shared RAM tables**. The MMI reads those tables **by calling MSM functions
  directly**: `IsCalling` A0CE5D90 alone has 22 MMI callers, and there are 27 MSM getter entry points with 69 MMI callers
  in A0CE4000..A0CE8000 alone. The SMS, SS and network paths are built the same way. Replacing the MSM layer would
  mean re-implementing its undocumented tables bit-exactly for dozens of readers. Expected effort: 2–3 weeks of
  reverse engineering at high risk. That is the "half-working" outcome the task forbids.
* **Below the MSM (MSM ↔ CC/MM/SS/SMS) the stack passes L3 messages by pointer.** CC hands the MSM the RR
  data-indication descriptor itself (`4046>405d msg 0000 w0 = a8f3897c`). So any cut below the MMI is already an
  **L3 cut**.
* **Recommended: an "RR-SAP HLE" (L3 cut).** Keep the firmware's MM, CC, SS, SMS, MSM, SIM manager and MMI stock. Do not
  run RR, L2, L1, the DSP cell or the TPU frame machinery. A host-side RR answers MM/CC/SMS at the RR service access
  point and feeds the existing `vnet.inc` L3 logic directly (no LAPDm, no blocks, no frames). The MM↔RR SAP has only
  ~10 primitives (§4.2), all seen in a trace. The L3 network side (location update, CC, SMS relay, USSD, DTMF, hold)
  already exists and is tested in `vnet.inc`. The stock MSM keeps every MMI-visible state consistent, including the
  call list, second call, hold and the call timer.
  Estimated effort: 3–4 working days including live tests (§6). Built and tested live the same day (§8); the old
  virtual-cell path was then removed.
* SIM: **keep `simcard.c`** (§5).
* **Update 2026-12-11 (later the same day): approved and implemented as `EL71_GSM=hle`, see §8.**

## 1. Tools made for this

* `runner/src/gsm/gbstrace.c` + `patches/hle.tsv` row 303 (first an opt-in `gbstrace.tsv`; now the same hook also
  carries the host RR, §8): hooks the firmware's PostMsg
  FUN_a0094480 (every GBS message: GBS_SendMessage, the stack's own senders, timers). Replays the 12 replaced Thumb
  bytes, so with `EL71_GBS_TRACE` unset it is transparent (verified: boot, calls, USSD, SMS on the PC).
  `EL71_GBS_TRACE=1` = messages crossing the stack boundary, `2` = every message with a stack process on one side
  (incl. MSM↔CC, MM↔RR; without L1 chatter and the SIM manager), `3` = all. For each body word that points to RAM,
  64 bytes behind it are dumped too.
  (PC: put an `.esn` next to the image, otherwise SExit 0x202 at boot.)
* (The research scripts, traces and dumps named below — `scratch/hle/…` — stay in the development tree; they are not
  part of the release.)
* `scratch/hle/gbswalk.py`: lists every GBS process (cepid, name, handler) from the RAM dump `flashes/EL71-ramdump`
  (group table A8DF6158: `grp = *(tbl+8+(cepid>>8)*4)`, members `*(grp+0x124)[i]`, count `*(u16*)(grp+0x130)`,
  process +0C cepid, +3C handler). Output: `scratch/hle/gbsprocs.txt`.
* Traces (PC, loop cell, `--sim on --cell on,plmn=99999,loop`, `EL71_CELL_MT=150`, scenario
  `scratch/hle/scn/trace2.scn`: switch on, MO call + DTMF + hang-up, USSD *122#, MT call answered + hung up, MO SMS and
  its echo): `scratch/hle/out-trace1/run.log` (mode 1), `scratch/hle/out-trace2/run.log` (mode 2).

GBS message layout (FUN_a0091766): header 0x18 bytes — +8 flags (prio << 8 | type), +C u16 destination cepid, +E u16
source cepid (FFFF = from a HISR), +10 u16 message id, +14 u16 body length; body at +18 (GBS_SendMessage: submess,
data0, data1 = 12 bytes).

## 2. Process map: the whole GSM/GPRS stack is GBS processes

There are no separate stack tasks. Every protocol entity is a GBS process, and most of them live in **group 0x40 =
Nucleus task T_ICL0 (prio 64)**, together with BT, IrDA, ENIP/LMAN and others (`scratch/hle/gbsprocs.txt`). Relevant
cepids:

| side | cepid | process |
|---|---|---|
| L1 | 4002 L1_STARTBIT, 4004 GPRS_BLOCKMAN, 4006 AFC, 4008 APC, 400C AGC, 4016 FC_REGEL, 401B GMEAS, 402D/4030 trace, **4040 L1_STATE_MACHINE** | frame-driven (TPU INT0/INT1, HISR H_GSMFRM) |
| L2 | **400A GSM_LAYER2** | LAPDm |
| RR | **4065 RR_Sublayer**, 4066 RR_CBCh, 4067 RR_Cell_Selection, 4068 RR_Cell_Reselection, 4069 RR_Measurement_Report, **406A RR_Sap0_Handler** (routes L2 data indications by PD) | |
| MM | **4064 MM_Sublayer**, 4056 CC_MMCC (CC's MM-connection side) | |
| CC | 4044 CC_SS, 4045 CC_Dtmf_Control, **4046..4055 CC_CALL_Control** (16 call instances), 4043 Test_Entity | |
| SS | 4062 L3SS_ENTITY | |
| SMS | 4070 SMS_L2IF, 4071/4074 SMS_CPT/CPO, 4072/4075 SMS_RLT/RLO, 4073/4076 SMS_TLT/TLO, 4077 SMS_SIMIF, 4078/4079 CBS | |
| MSM (stack-side managers for the MMI) | 4058 MSMONOFF, 4059 BCB, 405A MSMDTMF, 405B MSMCRSS, **405D MSMCall**, 4063 MSM_SS_ENTITY, 4093 AOC, 406B RCCL3 | |
| GPRS | 40BA SM, 40BB/40BC SNDCP, 40BD GAPI, 40BE MAC, 40BF/40C0 RLC, 40C1 GRR, 40C3/40C4 LLC, **40C5 GMM**, 40C6 GPRS_SMS | |
| SIM | 406E CHIPKARTE_PL (SIM manager; driver = our HLE slots 284/285) | |
| MMI side (group 0x42 T_MMIMN, 0x43) | **4209 MMI**, 420D SS_ENTITY (MMI part), 420E AOC_AL, 420F SMSAL, **4210 EMSAL**, 4211 MSMAL_TNH, 4212 CHIPKARTE_TOOLKIT (STK), 4213 SIM_DB_MANAGER, **421D CCALA_TNH**, 421F MMAL, 4221 RTCAL, 4224 AUDIO_MANAGER, 4205 SAE_REC_PLAY, 430C CALL_RECORDS, 431C EMS_FFS (SMS store), 4323 UDIAL | |

Consequence for "don't run the stack": a GBS process runs only when it gets a message. A process that gets no
messages costs nothing. L1 is the exception: it is driven by the TPU tick (the OS tick hook ITCM 0x67C calls the L1
frame handler A0984EAF on every INT0) and by INT1 while it has frame work. An L1 that RR never asks to search or
camp stays idle: no pipe-0 commands, no INT1 (GSM stage 1: before the fake cell existed, the L1 issued
nothing after boot).

## 3. The MMI ↔ MSM boundary (the requested cut) — what crosses it

All of the following crossed the T_ICL0 ↔ T_MMIMN boundary during the scenario (mode 1), apart from audio,
accessory and STK broadcasts:

| when | message | meaning (inferred) |
|---|---|---|
| dial | `4211>4059 0000 {1}` / `4059>4211 601e {1}` | MSMAL asks BCB (bearer capability) for call 1 |
| dial | **`421D>405D 0013 {u32 1}`** (len 4) | CCALA: "set up call 1". **The number is not in the message**: it is in MSM tables filled by MMI code calling into MSM functions (MakeVoiceCall A0930B10 → FUN_a09300fa → FUN_a09b66c0…). |
| call progress | **`405D>4209/430C/4E00 6009 {call id, state}`** (state 0 setup, 1 alerting/proceeding, 2 active) | call state broadcast; `405D>4224 7000` (audio manager, 28 bytes), `405D>4205 7080/7084` (ring/alert tones), `405D>420E 60a6/60a7` (AoC), `405D>4212 6193/60c9` (STK events) |
| DTMF | **`4209>405A 0004 {ascii}`** start, `{0x80 \| ascii}` stop; `405A>4209 6005` done | |
| hang up | **`4209>405B 0006 {0, call 1, ffff}`** | "release call 1" (CRSS = call related SS: also hold/swap/conference) |
| end | `405D>4211 600b {01 00 10 08 00 00}` | call ended, cause |
| MT call | `405D>4211 6015 {1}`, `405D>4212 60c9`, `405D>4224 7000` | incoming call 1 (caller id again in MSM tables) |
| answer | **`4209>405D 0018`** | |
| USSD | **`421D>4063 0001 {0f000306, ptr}`**; answer **`4063>420D 60e2 {ptr to packed text, dcs/len}`** | |
| MO SMS | **`4210>4076 0064 {ptr to submit descriptor}`** (EMSAL → SMS_TLO), `4076>4212 60d8` (MO SMS control by SIM), `4076>4210 6103` result | |
| MT SMS / store | `4077>4210 6120/6101/6100`, `4210>4077 0066/0067`, store via `4077>431C` | |
| network | **`4064>4209 6130`** (registration state changed), `6134` (MM connection active/idle), `4064>4212 60c9` (location status to STK), `4064>4221 6172` (time/zone info) | the MMI then reads the state through getters |

All of these are 4–12-byte messages: an index, a state, or a **pointer into the sender's RAM**. The content (numbers,
call list, cause, PLMN/LAC, operator name, SMS TPDU, USSD text) stays in MSM/MM/SMS-owned structures. MMI code reads
those structures through direct calls (IsCalling A0CE5D90 ×22 callers, GetTypeOfCall A0CE6592 ×9, IsIncognitoCall
A0CE5752, RamCallState A8EF6D6C, RamNet A8EFA56E, RamNetOnline A8E69058, GetNetAccessMode, signal cache A8EA3FF8 …).
A host MSM would have to reproduce those layouts exactly, and none of them is named (the PS code has no trace strings,
`fwsrc/fw/modules.tsv` gives no modules there). **This is the reason for the negative verdict on the target cut.**

## 4. The MM/CC/SMS ↔ RR boundary (recommended cut)

### 4.1 What runs, what stops
Keep: MMI, MSM*, CC (4044–4056), MM 4064, L3SS 4062, SMS 4070–4077, SIM manager 406E, GMM 40C5 (receives RR
indications; it needs a "no GPRS" answer).
Replace by host code: RR 4065–4069 and RR_Sap0 406A as seen by MM/CC/SMS, plus the network side (vnet.inc L3).
Never started: L2 400A, L1 4002–4040, the DSP cell (`vdsp.c` blocks), TPU INT1, `--cell`.
Messages addressed to RR processes are taken in the PostMsg hook (the `gbs_post` slot is already in place for this).
Rewrite the destination cepid to a non-existent one: PostMsg then frees the message itself (FUN_a0094364/A009432E
path). The HLE then answers by posting GBS messages from the host. Do that with `hle_call_guest` of GBS_SendMessage
A0091EAA / the firmware's own allocator, at a safe point on thread F (as `dev/simdd.c` does with its driver callback).

### 4.2 The RR SAP, as traced (MM_Sublayer 4064 ↔ RR_Sublayer 4065), all 12-byte GBS messages, flags 0x302/0x402
| dir | id | body | meaning (inferred from the sequence) |
|---|---|---|---|
| MM→RR | 0000 | `{0/1, ptr a8ea3fc8}` | RR_ACT_REQ: select PLMN (ptr = MM's PLMN/selection block, `99 09 99 …` = 999-99) |
| RR→MM | 0006 | `{0x1b, 0, 1}` | RR_ACT_IND / cell status (sent after camping and after every release) |
| MM→RR | 0002 | `{est cause, ptr a8f4fe00}` | RR_EST_REQ with the initial L3 message at ptr (`05 08 70 …` LU request cause 6; `05 24 71 …` CM SERVICE REQUEST cause 4 = call, 8 = SMS, 7 = SS; 2 = paging response) |
| RR→MM | 000a | `{}` | RR_EST_CNF |
| RR→MM | 000b | `{}` | RR_EST_IND (paging: MT call/SMS) |
| RR→MM | 0009 | `{0x0308, 0}` | ciphering / sync (to be decoded) |
| RR→MM | 000d | `{2, 1}` | RR_SYNC_IND channel mode = TCH/F speech (→ `4064>4056 0001` → `4056>405D 000e` → MSM switches call audio) |
| RR→MM | 000c | `{0x200, 1}` | RR_REL_IND (normal) |

Downlink L3 data: L2 posts `400A>406A 0039 {sapi, ptr L2 buffer}`. RR_Sap0 406A routes by protocol discriminator
with a descriptor at **A8F3897C** `{u32 tag, u32 0x0d, u32 offset, u8 flags…, ptr buffer A8F38880, u32 len, …,
fn A0DB4FB9 (release)}`: MM `406A>4064 0008`, CC `406A>4046/404E 0000 {ptr}`, SS `406A>4062 0008`, RR's own messages
`406A>4065 0039`. SMS (SAPI 3) comes straight from L2: `400A>4070 0068 {8, ptr}` / ack `400A>4070 0066`.
**Uplink L3 data does not go through GBS.** CC SETUP, CONNECT ACK, DISCONNECT and SMS CP-DATA reach L2 through a
direct function call (no PostMsg between `4056>4046 0004` and the SETUP leaving L2). That call is the one open RE item
(§6 step 2).

### 4.3 What the host side must provide (mapping to existing code)
* ACT_REQ → "camped on PLMN of the modem, LAC/CI": `RR_ACT_IND`, plus the RR-owned globals that MM/MMI read (RamNet
  A8EFA56E cell info, LAI). Signal bars: keep writing A8EA3FF8 from the modem, as vdsp.c does now, but from a 1 s
  host timer instead of per frame.
* EST_REQ → `vn_channel_start` + `vn_l3(initial message)` → EST_CNF; uplink DATA_REQ hook → `vn_l3()`;
  `vn_queue()` output → a downlink descriptor + `406A`-style routing message; release → REL_IND; `vn_tch_start` →
  SYNC_IND channel mode (the MSM then sends the audio-manager messages that `voicepath.c` already keys on). Paging
  (MT call/SMS/USSD) → EST_IND. MM INFORMATION (operator name) is sent by vnet as now. Number type ('+'/0x91) is
  carried in the L3 IEs exactly as vnet does today: the HLE adds no number handling of its own.
* `vnet.inc` needs an L3-only entry/exit, with LAPDm, SACCH and the frame timing bypassed. Change it with care: it
  also carries the other agent's TON fix and must keep serving the old `--cell` path unchanged. Do it as a new
  wrapper (`gsm/rrhle.c` including vnet.inc), not as edits to the shared logic.
* GPRS: `4065>40C1 0005` / `4064>40C5 000c..000e` show RR/MM telling GRR/GMM about the cell. Answer "GPRS not
  supported in this cell" (SI13 absent), so that GMM never tries to attach.

### 4.4 What this does not change
The user's point "every feature is faked as air signalling" still holds for an L3 cut. A second call, hold, swap and
conference remain 24.008 CC/SS messages in vnet, mapped to QMI MANAGE_CALLS. These are standard, specified messages,
though: the MMI and MSM behave exactly as on a real network, and none of it needs RE. STK menus need a SIM that has a
toolkit (§5).

## 5. SIM: keep simcard.c (recommendation)
* The MMI needs a card for its phonebook, SMS storage and switch-on. `simcard.c` + `adn=modem` already gives that,
  without touching the real SIM.
* Real-SIM passthrough over QMI UIM (raw APDUs through a logical channel) is possible in principle, but it has costs.
  The modem keeps its own session open on the card and must not be disturbed. EF writes from EL71 (SMS store, LOCI,
  FPLMN) would land on the real card, which the safety rules forbid. PIN handling would also become EL71's job.
* The only thing passthrough would add is the real **STK menu**. If that is wanted later, do it separately over QMI
  CAT (0x0A: menu/terminal response) into CHIPKARTE_TOOLKIT 4212. It does not need SIM passthrough.

## 6. Plan for the RR-SAP HLE (`--gsm hle`, el71.conf `GSM=hle`), with estimates
1. RR_ACT_REQ/IND and the globals MM and the MMI read after camping (LAI, RamNet, cell state). Done when the idle
   screen shows the operator with no `--cell` and the L1 never gets FC_INIT (PC). **0.5 day**
2. Uplink: find the DL data-request function(s) MM, CC, SS and SMS call (start at L2 400A handler A0D43EE8 and its
   queue; break on the SETUP bytes) and hook them. Downlink: build the A8F3897C-style descriptor with the firmware's
   own buffer pool, or post `400A>406A 0039` with an L2 buffer and let RR_Sap0 route it (cheaper, if 406A needs no
   L2 state). **1 day**
3. EST/REL/paging/SYNC (TCH mode, ciphering 0009) on vnet's L3. Done when the PC loop runs LU, MO/MT call, DTMF,
   hold, SMS both ways and USSD menus with the same scenario as `scratch/hle/scn/trace2.scn`. **1 day**
4. Mode switch (`--gsm hle` = `--sim` + modem bridge + RR HLE, no `--cell`; old flags untouched), unit tests (SAP
   encoder/decoder, routing, PostMsg filter), CPU check on the phone (target: idle the same as without GSM, ~3–4 % of
   one core instead of ~16 %). **0.5 day**
5. Live tests on the Nokia (test number only, after approval). **0.5–1 day**

Risks: (a) RR also feeds MMI-visible state not seen in this trace (network search lists, cell broadcast, NITZ, the
"No network" path) — each one is found with the tracer when a screen looks wrong; (b) the uplink hook point may be
shared with GPRS LLC; (c) the descriptor/buffer lifetime (release function A0DB4FB9) must be honoured or the pool
leaks (the GBS pool census in gbsdiag.c catches that); (d) the L1 frame handler still runs on every OS tick — measure
whether that matters for deep sleep (if it does, the tick hook can skip the L1 call when the L1 is idle).

## 7. Cheaper alternative (not chosen, recorded)
Keep the current design and cut its CPU cost instead. On a real phone the L1 sleeps between paging blocks (DRX) by
programming TPU SKIP/OFFSET plus the 32 kHz sleep timer (OSC32kHz_DRIVER_PROCESS 4032). `dev/tpu.c` does not model
SKIP/OFFSET (see its header), so the emulated L1 runs every frame. Modelling L1 sleep could take most of the 16 %
away while the fake cell stays. It does nothing about the TPU resync and call-crash risk, or about the flakiness, so
it is weaker than §4.

## 8. Implementation: `EL71_GSM=hle` (2026-12-11)

### 8.1 Switch and image
* Since the removal of the old path (2026-12-11) this is **the** GSM of EL71: on whenever the runner gets `--sim` or
  `--modem` (el71.sh passes both unless `$P/NO_GSM`), `EL71_GSM=off` runs the stock stack without network. `--cell`
  is accepted and ignored.
* Image: rows 303 (PostMsg), 304/305 (L2 request entries) are in `patches/hle.tsv`; row 286 (l1_slot_set) is gone.
  Runner-bound slots 470/471 (OS-tick L1 call, H_GSMFRM entry) have no rows. The PostMsg hook is a direct jump into
  the host (no kernel trap), ~500 messages/s without GSM traffic.
* Files: `runner/src/gsm/gsmhle.c` (plumbing), `gsmrr.c` (host RR at the RR SAP), `gsmnet.c` (vnet.inc L3 + the
  modem bridge), `gbstrace.c` (PostMsg hook + tracer), `include/gsmhle.h`, `tests/test_gsmhle.c`; hooks in
  `dev/simdd.c` (LOCI at card power-on), `simcard.c` (`simcard_set_loci`), `sublcd.c` (outer screen on while an
  incoming call rings / on SMS), `scn.c` (`waitmt`), `dev/pm.c` / `dev/memtrim.c` (call up = gsmnet_in_call).

### 8.2 How it works
* **Nothing below MM runs.** Every GBS message to L1 (4002..4040 L1 group), L2 400A, RR 4065..406A or the GPRS
  radio side (40BE..40C2) is taken in the PostMsg hook: its destination is rewritten to the non-existent 40FE and
  PostMsg frees it (logged only in the firmware's lost-message ring). The OS tick's L1 call `*(0x81AF0)` is
  replaced by the host (slot 470), so the L1 frame code never runs. Measured on the phone: TPU INT1 0, resyncs 0.
* **Injection** (host → firmware): the injection queue is drained in HISR context. H_GSMFRM's entry is replaced
  (slot 471) and activated from the tick when the queue is non-empty. Messages are allocated with the firmware's
  FUN_a0091766, which takes an explicit source cepid (RR 4065, RR_Sap0 406A, L2 400A as in the stock trace), and
  are posted with PostMsg.
* **RR SAP (MM 4064 ↔ RR 4065)**: RR_ACT_REQ 0000 → the serving-cell record **A8EFA7E4** (+0 LAI, +A u16 1,
  +C 0x1B, +1C 1) is filled, and RR_ACT_IND 0006 {0x1B,0,1} is sent. RR_EST_REQ 0002 {cause, {len, L3}} →
  RR_EST_CNF 000A (paging answer, cause 2 with no message: 000B, and the host RR builds the PAGING RESPONSE).
  Paging → 406A>4064 000D {4,1}. CHANNEL RELEASE → RR_REL_IND 000C {0x200,1}, then RR_ACT_IND again.
  ASSIGNMENT COMMAND → RR_SYNC_IND 000D {2,1} (MM → MMCC → MSM switch to speech), and ASSIGNMENT COMPLETE is fed
  back to vnet.
* **Downlink L3**: descriptor **A8F3897C** `{+0 0xAF, +4 seq, +8 frame, +C 0, +10 buffer A8F38880, +14 length,
  +20 A0DB4FB9}`, as RR_Sap0 delivers it. MM: 406A>4064 0008 {0, desc}. CC: 406A>(4046 + TI value, + 8 for
  network-initiated transactions) 0000 {desc}. SS: 406A>4062 0008 {desc, 0x0F} with prio 0. SMS (PD 9) goes
  straight to CPO 4074 (EL71's transactions) or CPT 4071 as 4070>40xx 006C {A8F38900 = {u32 len, CP msg}, 1/0},
  after 400A>4070 0065 (SAPI 3 up). One message per 18 ms (the descriptor is a single buffer).
* **Uplink L3** is not a GBS message: MM/CC/SS call the L2 request function FUN_a0d43f8e(req), and SMS_L2IF calls
  its copy at A0D440AA. Both are hooked: `req = {u8 kind (3/4 data, 1 establish), u8 sapi (0; 7/0x0B = SAPI 3),
  u16, u32 buffer, u8 length}`. Data goes to vnet. SAPI 3 establish → 400A>4070 0066. SMS_L2IF also needs
  A8F370E4 = 1 (set at RR_EST).
* **Camping without a location update loop**: at the virtual card's power-on, EF LOCI is set to the cell's LAI as
  "updated", without a TMSI. MM then does its normal IMSI-attach LU, which vnet accepts; MM INFORMATION carries the
  operator name (the modem's SPN / PLMN name, as before).
* **L3 network**: gsmnet.c includes vnet.inc and a copy of vdsp.c's modem bridge (calls, SMS, USSD, '+'/0x91
  numbers unchanged). LAPDm is bypassed: SAPI 3 link setup and TCH-uplink supervision are faked, and CHANNEL RELEASE
  is emitted when the queues are empty. `EL71_GSM_LOOP=1` = loop far end for PC tests.
* Signal bars: A8EA3FF8 from the modem once a second.

### 8.3 Tested
* PC (qemu, loop): LU + operator, USSD final answer, MO call (setup/alerting/connect/hang-up), MO SMS (RP-ACK),
  MT SMS (paging, SAPI 3, delivered), MT call (paging, SETUP, answer, hang-up). `make test`: 102/102, including
  `tests/test_gsmhle.c`.
* Phone (Nokia 2780, real modem, headless): registration, the idle screen shows the operator ("Yezzz!") and 4 bars.
  Idle CPU of el71run over 130 s: **5.6 % (hle) vs 8.2 % (old --cell)**, same script, KaiOS running. TPU INT1
  0 vs 54822, resyncs 0 vs 2.
* Live (2026-12-11, user's test number): USSD *111#; MO call national and '+380…' (TON 0x91), far-end and EL71
  hang-up; MO SMS; MT SMS (operator, 3 parts); MT call answered, held, retrieved, hung up (run E); earpiece audio.
* CPU idle, screen mode, KaiOS stopped (same build, 160 s): no GSM 7.5 %, GSM 5.5 %; 10 min idle 5.3 %, exit 0,
  RSS flat. GSM code is not in the profile; the rest is MMIO traps of general peripherals (gptu1, i2c, scu, gpio).

### 8.4 Known gaps / next
* Call waiting / a second call / conference: not supported (not needed, user 2026-12-11). Hold/retrieve of the one
  call works live (run E).
* RR's other outputs (network search list, "No network" when the modem is unregistered, cell broadcast, NITZ) are
  not emulated.
* Removed with the old path (2026-12-11): `runner/src/gsm/vdsp.c`, `include/vdsp.h`, `tests/test_tpu_order.c`,
  hle.tsv row 286, the TPU INT0/INT1 ordering in `dev/tpu.c`, the vdsp calls in `dev/baseband.c`, `main.c` (`--cell`
  now ignored), `dev/pm.c` (lean ticks are the default now), `dev/memtrim.c`; `--cell on` in `tools/phone/el71.sh`.

### 8.5 Status-bar data type (G/E/3G/4G, 2026-12-11; `runner/src/gsm/netrat.c`)
* Modem: NAS GET_SERVING_SYSTEM (already polled every 5 s) TLV 0x01 `ps_attach_state` (1 = attached) + radio
  interfaces, TLV 0x11 data service capabilities. `qmi_data_type()`: no PS attach → none; LTE → 4G; UMTS/TD-SCDMA
  → 3G; GSM → E if the cell lists EDGE (cap 2), else G. Hold filter: a new type is shown after 6 one-second
  updates (two polls must agree).
* G/E = the firmware's own indicator: the signal icon (FUN_a05c244a) picks its picture table by the GAPI state block
  A8EF81D8 (+2 IsGPRS, +4 EDGE) and IsGPRSEnabled (EL71 setting). The block is written only by FUN_a0d84a10, from
  the GAPI process 40BD message 0x25 {state, edge}; the host sends that message (src GMM 40C5) whenever the block
  differs from the wanted state.
* 3G/4G: state 1 + the "attached" picture tables A8F59504/1C/34 (6 levels, line none/1/2) pointed at 12 dynamic
  pictures 0x4EAB..0x4EB6 (GetPITaddr dynamic range 0x4E20+i, table A8E90174; the firmware uses slot 0 only): the
  firmware's own "GPRS" pictures of each level (picture table A1B01958, RLE 0x88) with the label redrawn as "3G"/"4G"
  (same box x30..51 y7..15, same font), RGB565 in a host page at 0x0F020000. Stock ids are restored when leaving
  3G/4G. No image change, no VKP.
* Not used, recorded: patch 8440 (in the user's full flash: the iconbar builder calls the ELF-icon walker A0069620
  via A05C2652) would allow an extra iconbar icon (tried: works, hle row on A0069620, but the icon sits apart from
  the GPRS/EDGE label, mkimage must allow a hook on user-patch code); 7403 Pictures add-on and 10988 need ElfPack
  code that is not in the base.
* `EL71_NETICON=0` off; PC test knob `EL71_NETICON_FAKE="0:G,60:3G,80:4G"` (seconds since start: type).
