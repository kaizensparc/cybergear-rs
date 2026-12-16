# CAN communication type 8 — the 0x2xxx configuration write protocol

Interoperability notes for the user's own Xiaomi CyberGear motor, so the
controller can set configuration registers (specifically `CAN_TIMEOUT`,
index `0x200C`) and persist them to the motor's parameter flash **without
touching the CAN baud rate**.

All addresses below are static evidence from the app image
`MCU_Motor_APP_V1.2.1.5_20231122.bin`, loaded at base `0x08002000`
(the vendor resource-pack image; SHA-256 `3a3f…7601`, see
`firmware::KNOWN_IMAGES`). The CyberGear manual documents only
communication types 0–7, 17, 18, 21, 22; type 8 (and 9) are internal and
used by Xiaomi's own PC tool. **Verify the user's motor actually runs app
1.2.1.5** before trusting any of this (the motor's own app version is read
with type 9 / index `0x1003`; the bootloader on the user's unit is *not*
one of the known-verified builds — see `firmware.rs` tests).

## Dispatcher

`fn can_rx_dispatch @0x08002850`. The received frame is parsed into a RAM
struct by `0x080069be`; the communication type is `byte7 & 0x1f` of that
struct (= bits 24–28 of the 29-bit id). A `tbb` jump table at
`0x08002882` selects the handler:

| type | handler | meaning |
|---|---|---|
| 8 | `0x08009ae4` | **config write** (this document) |
| 9 / 17 | read handlers | read a parameter, reply with the value |
| 18 | `0x08009224` | single-param write — **only accepts `0x7000..=0x7020`** (`sub #0x7000; cmp #0x21; bhs reject`), so it cannot write `0x2xxx` |
| 22 | `0x08002b40` | set CAN **baud** code and save (see below) |

## Request frame — type 8

Argument marshalling at the call site `0x08002ae8 … bl 0x08009ae4 @0x08002b00`:

```
08002ae8  ldr  r0,[rx]          ; rx frame struct
08002aea  ldr  r0,[r0,#4]       ; r0 = 29-bit id
08002aec  lsrs r0,r0,#8
08002aee  ubfx r0,r0,#8,#2      ; r0 = id bits 16-17  = MODE  (0..3)
08002af4  str  r0,[sp]          ; -> 5th arg (mode)
08002af6  ldrb r2,[r3,#0xe]     ; data[3]  = word sequence
08002af8  ldrb r1,[r3,#0xd]     ; data[2]  = kind
08002afa  ldrh r0,[r3,#0xb]     ; data[0..1] = index (u16 LE)
08002afe  adds r3,#0xf          ; &data[4] = value word pointer
08002b00  bl   0x08009ae4       ; (index, kind, seq, &value, mode)
```

Identifier (29 bits), built like every other command frame
(`bits 24-28 type · bits 8-23 data area · bits 0-7 target`):

```
bits 28..24 = 8          communication type
bits 23..18 = 0
bits 17..16 = mode       0 write · 1 write+save · 2 save-only · 3 FACTORY RESET
bits 15..8  = host id    (the master / sender id)
bits 7..0   = motor id   (target node)
```

Data bytes:

```
data[0..2] = index (u16, little-endian)   e.g. 0C 20 for 0x200C
data[2]    = kind  (must equal the register's declared kind, see table)
data[3]    = word sequence number (0 for the first 32-bit word)
data[4..8] = one 32-bit value word (little-endian)
```

Values wider than 4 bytes are sent as several frames with increasing
`data[3]`; every 0x2xxx register of interest here is ≤ 4 bytes, so a single
frame with `seq = 0` suffices.

### Modes (`fn config_write @0x08009ae4`)

* **mode 0 — write.** Validate, stage the word (`0x20000b4c` buffer), and on
  the last word apply it to the live RAM parameter via
  `0x08006f28` + `memcpy 0x08002340`. No flash write.
* **mode 1 — write + save.** As mode 0, then calls the flash save routine
  `0x080038a4` (status 9 if the save fails, 8 if a save is already busy).
  This is the one-frame "set and persist" path.
* **mode 2 — save only.** `cmp r8,#2 @0x08009b60`: calls `0x080038a4`
  immediately and replies; no value is written. Equivalent to flushing the
  current live parameters to flash.
* **mode 3 — FACTORY RESET + REBOOT.** `cmp r8,#3 @0x08009b9a` →
  `bl 0x080025a0`, which clears the "valid params" flag, erases the
  parameter flash and writes `SCB->AIRCR (0xE000ED0C) = 0x05FA0004`
  (`SYSRESETREQ`) then spins. **This frame must never be emitted.** The
  library makes it unrepresentable (mode is derived from a `bool`, so the
  wire value is only ever 0 or 1).

### Validation and reply status

The handler accumulates a status in `r9`; the reply is a **type-8** frame
with the status in **id bits 18–21** (`orr rX, status, lsl #10; bfi id,#8,#16`
at `0x08009c90`/`0x08009d1c`). Reply addressing is the normal reply layout
(`bits 0-7 = host`, `bits 8-15 = motor`, `bits 16-17 = mode`,
`bits 18-21 = status`, `bits 24-28 = 8`).

| status | source | meaning |
|---|---|---|
| 0 | — | OK |
| 1 | `0x08009c08` | offset ≥ group bound (index out of range) |
| 2 | `0x08009c1c` | group 1 or 3 (read-only group) |
| 3 | `0x08009c34` | `data[2]` kind ≠ register's declared kind |
| 4 | `0x08009c4a` | `data[3]` ≠ expected next word sequence |
| 5 | `0x08009c58` | word sequence ≥ word count |
| 6 | `0x08009ce8` | apply (`0x08006f28`) failed |
| 7 | `0x08009cc6` | write blocked (the motor's "running" flag `0x200007e4` is set) |
| 8 | `0x08009b78`/`d18` | save busy |
| 9 | `0x08009b72`/`d12` | save failed |
| 10 | `0x08009b3c` | mode ≥ 4 (bad mode) |

The index/group split: `group = index >> 12`, `offset = index & 0xFFF`.
Group bounds (number of entries) live at `0x0800d47e` (group 2 = 26, i.e.
`0x2000..=0x2019`); the 16-byte config entries at `0x0800d488` carry the
RAM pointer (`+4`), display min/max (`+8`/`+0xA`, **scaling only — not
enforced on writes**) and the kind (`+0xD & 0x1f`); the kind→size table is
at `0x0800d473`.

## Save semantics (`fn save_params @0x080038a4`)

`cpsid i`, erases the parameter flash (`0x0807E000..0x08080000`), then writes
a 10-byte header (from `0x20000b42`) followed by **the 26 group-2 config
registers** (`0x2000..=0x2019`), each read from its *current live RAM value*
via the config-entry RAM pointers and the kind→size table (loop
`cmp r4,#0x1a @0x080039a2`).

**Does the save keep the current baud byte? Yes.** The CAN baud code is a
*separate* byte at `param_struct + 0xC9`. It is written **only** by the
type-22 handler (`0x08002b48: ldrb …,[rx+0xb]; strb …,[base+0xC9]; bl save`)
and is read back at boot (`0x08008438`: `base+0xC9` == 1/2/3/4 →
1 M / 500 k / 250 k / 125 k). A type-8 write to `CAN_TIMEOUT` touches only
RAM `0x2000081c`; it never writes `+0xC9`, and the save routine re-persists
whatever value `+0xC9` currently holds (the one already in effect). So
**saving `CAN_TIMEOUT` via type 8 preserves the current baud rate** — as
long as no type-22 frame is sent. The library never sends type 22.

## CAN_TIMEOUT (index 0x200C)

* RAM `0x2000081c`, **kind 4 (uint32)**, one 32-bit word.
* Config-entry display range min 0 / max 1000 (`0x0800d488` entry 12,
  bytes `+8`/`+0xA`) — a *display* range; the write path does **not** clamp
  or range-check the value. The manual lists default 0, max 100000.
* Default 0 → watchdog disabled (the motor holds its last command if the
  host stops talking; this is exactly the hazard the user wants to remove).

### ⚠ Unit / tick rate — UNVERIFIED (open question)

The manual annotates `CAN_TIMEOUT` as a "CAN timeout threshold" and the
common convention is 20 kHz control ticks (so 20000 ≈ 1 s), but **this could
not be confirmed from the firmware**:

* The literal `0x2000081c` occurs in the image **only** inside the parameter
  descriptor tables (`0x0800d54c`, and the secondary table near
  `0x0800d50c`) — i.e. the read/write/save plumbing.
* A whole-image sweep tracking register-relative loads (`ldr rX,[base,#imm]`
  resolving to `0x2000081c`) found **no instruction that reads it** as a
  countdown/threshold in app 1.2.1.5.

So on this image either the watchdog is not wired up, or the value is read
through a pointer that static analysis did not resolve. **Treat the
timeout's unit, and whether setting it actually stops the motor on this
firmware, as unverified — confirm on hardware** (set e.g. 20000, stop
sending, and check the motor disables within ~1 s; also re-check against the
motor's real app version). The protocol for *writing and persisting* the
value is fully verified; its runtime *effect* is not.

## Registers refused by the writer

* `0x200A` CAN_ID and `0x200B` CAN_MASTER — changing the node/master id
  breaks communication; refused (`ConfigError::RefusedRegister`).
* Anything outside `0x2000..=0x2019` — refused (`ConfigError::IndexOutOfRange`).
* The CAN baud rate is **not** a 0x2xxx register and is unreachable by type 8
  (it is type 22 only); the writer can never change it.

## Config table (0x2000..=0x2019), verified kinds

`kind`: 0=u8 · 2=u16 · 3=i16 · 4=u32 · 6=f32 (sizes from `0x0800d473`).

| index | name | kind | RAM |
|---|---|---|---|
| 0x2000..0x2003 | echoPara1..4 | 2 (u16) | 0x20000132.. |
| 0x2004 | echoFreHz | 4 (u32) | 0x2000012c |
| 0x2005..0x2008 | MechOffset, MechPos_init, limit_torque, I_FW_MAX | 6 (f32) | |
| 0x2009 | motor_index | 0 (u8) | 0x20000295 |
| 0x200A | CAN_ID | 0 (u8) | 0x20000020 |
| 0x200B | CAN_MASTER | 0 (u8) | 0x20000819 |
| **0x200C** | **CAN_TIMEOUT** | **4 (u32)** | **0x2000081c** |
| 0x200D | motorOverTemp | 3 (i16) | 0x20000830 |
| 0x200E | overTempTime | 4 (u32) | 0x2000085c |
| 0x200F | GearRatio | 6 (f32) | 0x20000814 |
| 0x2010 | Tq_caliType | 0 (u8) | 0x200001c4 |
| 0x2011..0x2019 | filter/PID gains, limits | 6 (f32) | |

(Mirrors `firmware::CONFIG_TABLE_V12`.)

## Frame sequence to set CAN_TIMEOUT = "1 s" and persist it

Host id `H`, motor id `M`. One mode-1 (write+save) frame:

```
id   = (8<<24) | (1<<16) | (H<<8) | M        ; type 8, mode 1
data = 0C 20 04 00  <v0 v1 v2 v3>            ; index 0x200C, kind 4, seq 0, value u32 LE
```

For value 20000 (`0x00004E20`): `data = 0C 20 04 00 20 4E 00 00`.
The motor replies type 8 with status 0. Read back with type 17
(`read_config_register` / the writer's built-in verify).

* **Verified:** the id/mode/data layout, kind 4, the save path and its
  baud-preservation, the mode-3 danger, the status codes.
* **Assumed / unverified:** that `20000` means one second (manual
  convention, not confirmed in firmware), and that the motor acts on
  `CAN_TIMEOUT` at all on app 1.2.1.5 (see the open question above).

## Open questions

1. CAN_TIMEOUT unit and whether the watchdog is implemented in app 1.2.1.5
   (no consumer found statically). **Hardware test required.**
2. The user's motor's actual app version (the analysed image may differ).
3. Reply `host id` field position (`0x20000022`) is assumed to be the master
   id; the status bit positions and type are verified, the host echo is not
   critical to matching the reply.
