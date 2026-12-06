# Tesla Model 3 PCS (DC-DC + On-Board Charger) — Firmware RE Findings

**Date:** 2026-12-06  ·  **Scope:** owned firmware only, read-only analysis.
**Package:** `2026.26.6.5` service image, gen1 PCS (`PCS_DCDC_charger_*`).
**Authors:** Damien Maguire's open-source 8HP/EV-conversion effort (CAN side: "Fred"; handler/firmware side: "Ian").
**Confidence labels used throughout:** `[C]` = read directly from the firmware · `[I]` = inferred · `[H]` = hypothesis.

This document consolidates: `PCS_HANDLER_SCALES.md`, `PCS_COMMAND_STRUCTURE.md`, `HANDOFF_FRED.md`,
`FRED_PCS_CAN.md`, and the PCS firmware-structure notes. It reports what the firmware does; it contains
**nothing** about immobiliser, seed/key, ISN, module unlocking, or image extraction, and no encrypted or
signed region was decrypted or bypassed (see §8).

> **Correction (6 Dec 2026, from the 2019.36.2.1 package).** A second, older service package (`2019.36.2.1`,
> 11 gen1 variants, plaintext, also read-only) was analysed. It changes four things in this document:
> 1. **0x204 (DLC 8) and 0x264 (DLC 6) ARE transmitted, in both 2019 and 2026 images.** CPU2 builds them and
>    hands them to CPU1 through shared memory; CPU1 sends them in the same task as 0x224, every 100 ms.
>    The earlier "no TX code for 0x204/0x264" came from searching CPU1 only. **0x504** is a boot/updater ID frame
>    (once per power-up, not from the application). **0x50A is not a PCS frame** (it appears in the
>    HV-controller-only logs and in no PCS image). Layouts are in §6.1. `[C]`
> 2. **0x2B2:** the 2026 images need DLC 7 and use signed-16 × 0.002. **The 2019 builds, and Damien's older
>    units, use DLC 5 and unsigned-16 × 0.001** (the repo's scale; it decodes the "500 W" log correctly). The
>    DLC 5 / × 0.001 version is the one that matches his hardware. `[C]` firmware / `[I]` unit.
> 3. DLC table 2019 vs 2026 vs his logs added (§4.1). 0x364 is DLC 2 in 2019 and in his capture, DLC 4 in 2026.
> 4. **Unit identification (§10):** bench unit = variant **411** (P4/A1, 48 A single phase). The unit in the
>    2020/2022 logs = **531** (P5/A3, three phase). Neither runs 2019.36.2.1, so his firmware is most likely
>    **older** than 2019.36. The 2019 builds are far closer to his units than any 2026 image.
>
> The charger state the controller should wait on before requesting power is **0x204 bits 0-3 (main state)
> and bits 4-5 (charge-enable state)**. This replaces any earlier advice to use 0x224 as a stand-in.

---

## ⚠️ 0. READ THIS FIRST — SCOPE & CAVEAT BOX ⚠️

> **ALL findings below are from gen1 variant 521** (the gen1 families 311–631 are structurally identical
> images, re-checked by pattern scan). **Damien's actual PCS unit is PROBABLY OLDER than every image in
> this package.** Evidence:
> - The repo (`stm32-M3-PCS/PCSCan.cpp`) deliberately sends command 0x2B2 at **DLC 3 or 5** and adapts
>   using the PCS's own "CAN rationality" alert (0x1E). Against these images that loop can never reach the
>   required DLC 7, so the repo logic only makes sense on a PCS that *expects* 3/5. `[I]`
> - Damien's capture (`CAN_Logs/pcs_msgs_only.csv`) shows **0x364 at DLC 2**, while all 12 gen1 images build
>   0x364 at DLC 4. `[C]`
> - ~~His capture contains TX IDs 0x204 / 0x264 / 0x504 / 0x50A, and none of the 12 images has any code
>   that transmits those.~~ **Corrected:** 0x204/0x264 *are* transmitted by these images too (built on CPU2,
>   see the correction note above and §6.1). 0x504 is a boot/updater frame; 0x50A is not from the PCS. `[C]`
> - **The 2019.36.2.1 builds expect 0x2B2 at DLC 5 with an unsigned × 0.001 power scale, 0x333 at DLC 4,
>   0x3B2 at DLC 8 and send 0x364 at DLC 2**, exactly as his logs show. That reinforces this caveat
>   (see §4.1 and §10). `[C]`
> - The images send **0x234 / 0x2B4** that his capture never shows. `[C]`
>
> **THEREFORE:** the DLC-7 / 0x2B2 facts in §4 are correct **for these images** but **may NOT apply to his
> hardware.** Before changing any code:
> 1. **Confirm 0x2B2 byte2 bit0 (enable) on the actual car.** `[I]` on unit.
> 2. **Prefer extending the existing alert-driven adaptation to step 3 → 5 → 7** (up on alert type 1 "too
>    short", down on type 2 "too long") over hard-coding DLC 7.
> 3. Treat the "0.002 kW/bit" power scale and the "enable = byte2 bit0" polarity as things to verify on the
>    unit, not blanket truths for all firmware.

---

## 1. CORRECTIONS & WITHDRAWALS (up front)

These revise earlier working notes from this effort. Each is confirmed against the CPU1 handler code `[C]`
unless marked otherwise.

1. **0x21D claim WITHDRAWN.** An earlier note called 0x21D (charge current limit) critical. It is **dead**:
   there is no RX branch for it and the raw ID appears nowhere in any of the 12 CPU1 images, 12 CPU2 images,
   or the bootloader (scanned as raw ID, ID<<2, ID<<5, and byte-pair forms). `[C]`
2. **The real critical command is 0x2B2** (charge power request), not 0x21D. See §4. `[C]`
3. **0x22A HV voltage setpoint is 1 V/bit, NOT 0.1 V/bit.** An earlier note said 0.1 V; the handler uses a
   signed 11-bit field at 1.0 V/bit (raw 0x177 = 375 V). `[C]`
4. **0xA4750 is the DCAN-B *hardware-instance* record, NOT the config descriptor.** The authoritative
   bit-timing/config source is **0xA5235** (build 521). 0xA4750 is what 0xA5235 points at. See §3. `[C]`
5. **FUN_000970a5 / FUN_00099753 are alert-raise / alert-clear, NOT a generic "Com PDU send/index" layer.**
   The integer argument is the alert number (1…0x77); RX length errors raise alert 0x1E, which is sent on the
   wire as the 0x424 frame. `[C]`
6. **0x23D is NOT handled** by the firmware (no RX branch). `[C]`
7. **Repo `ProcessTemps()` is slightly off:** it subtracts 0x3FF (1023) instead of 1024 for negatives
   (a 0.1 °C error below 0 °C only) and truncates to whole degrees. The on-wire temperature layout otherwise
   matches (§6). `[C]` for the firmware layout; the repo note is an observation on the repo.

---

## 2. CPU / channel overview  `[C]`

- Gen1 PCS is a **dual TI C28x** design (F2837xD-style), plaintext firmware.
- **CPU1** loads at **0x88000** — owns **all CAN** (Com/PDU), signal pack/unpack, supervisor/scheduler.
- **CPU2** loads at **0x82000** — the **power stage**. It does not drive the CAN controller, but it
  **builds the 0x204 and 0x264 frame contents** and publishes them in CPU2→CPU1 MSGRAM (0x3FA00, marker
  0xFA5F) for CPU1 to send (see §6.1). `[C]` (corrected: an earlier version said CPU2 had no CAN role at all.)
- Only **DCAN-B (base 0x4A000)** is used; DCAN-A (0x48000) is unreferenced.
- Setpoints cross CPU1 → CPU2 via **shared MSGRAM at 0x3FC00**. `[C]` address / `[I]` role.

---

## 3. CAN configuration / bit timing  `[C]` field values, `[I]` naming

- **Authoritative config = 0xA5235** (build 521; = 0xA5281 in build 512, which is shifted +0x4C words).
  It is the **initial-value image** (copy-table record, tag 0xFFEC at 0xA5232, destination RAM 0x15410) of the
  RAM CAN-controller object the driver actually uses.
- Field values read from the image: **prescaler 0x19 (25)**, **TSEG1 0x0D (13)**, **TSEG2 0x02 (2)**,
  **SJW 0x01 (1)** → **16 TQ**, **sample point 87.5%** (1 + 13 + 2).
- Bit rate: **500 kbit/s assuming a 200 MHz CAN kernel clock** — the clock is **`[I]`** (set by the
  bootloader, not in the app image); the field values are `[C]`. The BTR "field − 1" formula is `[I]`
  (verified on the sibling PMR image).
- **0xA4750** (= 0xA479C in 512) = DCAN-B hardware-instance record: `{0x4A000, 1, then 7 mailbox records →
  RAM 0x14DC0 + 0xE·k}` (14-word stride, 7 objects). `[C]`
- **0xA41B0** = start of a 7-entry mailbox descriptor table (stride 0x18) pointing at those records. `[C]`
- **Software RX router = FUN_0009058b** is the authoritative accept list: frame popped by FUN_00097b8e, ID
  matched by exact compare to a handler. Unknown IDs are **silently dropped**. `[C]`

---

## 4. Command frames (vehicle → PCS) — faults vs matches

All DLC/ID facts re-checked on all 12 gen1 builds (identical). Word0 = bytes0-1 (little-endian), word1 = bytes2-3.

### Faults (repo differs from THESE 2026 images) — but see §0 caveat

> **For Damien's (older) hardware the 2019 behaviour applies, not this one:** 0x2B2 at **DLC 5**, power
> **unsigned-16 × 0.001** (2019 handler FUN_00094372, constant 0x3A83126F), enable read from byte2 bit0,
> bytes 3-4 not read. This equals the repo's scale and decodes the 2020 "500 W" log (0x01F4 → 0.5).
> The 2020 log charged with byte2 = 0x00, so the enable bit's role is still `[H]`. `[C]` firmware.

- **0x2B2 — charge power request — 2026 handler FUN_0009620a `[C]`**
  - **Requires DLC 7.** Shorter → rejected (alert type 1), does nothing. Longer → processed (alert type 2).
  - On rejection, the **loss timer** (supervisor FUN_0008cd68) zeroes the power request and clears the enable
    flag after ~10 ticks without an accepted frame. `[C]` sequence, tick period `[H]`.
  - **Scale = raw signed-16 × 0.0020000001** (constant 0x3B03126F) = **0.002 per bit** (repo uses 0.001).
    Unit (kW) is `[I]`.
  - **Enable = byte2 bit0** (word1 & 1). The repo sets byte2 bit1 (0x02), which reads as **NOT enabled** here. `[C]`
- **0x333 — handler FUN_00093cac — requires DLC 5** (repo sends 4 → rejected). `[C]`
- **0x3B2 — handler FUN_000971e0 — expects DLC 7** (repo sends 8 → processed, alert logged only). `[C]`

### 4.1 DLC table: 2019 vs 2026 vs Damien's logs  `[C]` firmware, `[C]` logs

| ID | 2019.36 builds (all 11) | 2026 builds | His working-PCS log |
|---|---|---|---|
| 0x2B2 (to PCS) | **5** | 7 | **5** (2020/2022 logs; the IPC/HVCON logs use 3) |
| 0x333 (to PCS) | **4** | 5 | **4** |
| 0x3B2 (to PCS) | **8** | 7 | **8** |
| 0x364 (from PCS) | **2** | 4 | **2** |

Every 2019 handler uses the same guard as 2026: shorter than expected → rejected plus one 0x1E "too short"
alert; longer → processed plus a "too long" alert.

### Command layouts that MATCH the repo

- **0x22A — HV/DC-link control — handler FUN_00092cbb — DLC 4 `[C]`**
  - bytes0-1: aux/precharge voltage request, **signed 16 × 0.1 V**.
  - byte2 bit0-1: control mode (0 = shutdown, 1 = support/run `[I]`).
  - byte2 bit2: flag A ("charger HW enable" `[I]`). byte2 bit3: flag B ("DC-DC HW enable" `[I]`).
  - **HV voltage setpoint: signed 11-bit at bits 20-30 (byte2 hi-nibble + byte3 b0-6), 1.0 V/bit**; raw −550
    (0x5DA) = "not available" sentinel. e.g. 0x177 = 375 V.
- **0x13D — CP/charge status — handler FUN_00095315 — DLC 6 `[C]`**
  - byte0 b0-2: 3-bit state. **byte1: AC current limit (ACILim), unsigned 8 × 0.5 A.**
  - byte2: second current field × 0.5 A. byte3 b0-1: 2-bit enum.
- **0x25D — connector/region — handler FUN_00094fe2 — DLC 8 `[C]`**
  - **byte0 bits0-1: region/connector type** (0 US Tesla, 1 Euro IEC, 2 GB, 3 IEC-CCS — repo comment, `[I]`).

---

## 5. Dead command IDs  `[C]`

**0x20A, 0x212, 0x21D, 0x232, 0x23D** have **no RX branch** in FUN_0009058b and are **not referenced anywhere**
(12 CPU1 + 12 CPU2 images + bootloader, four encodings scanned). Unknown IDs are silently dropped, so sending
these does nothing on gen1. They are likely for a different/older PCS. Optional to drop from the repo; harmless if left.

---

## 6. Status frames (PCS → vehicle)

TX frames are built by per-ID packers and sent via FUN_00097d7f (buffer: 4 payload words, [4]=ID, [5]=DLC,
[6]=channel). IDs produced by code, identical in all 12 images: **0x224, 0x234, 0x2A4, 0x2B4, 0x2C4, 0x364,
0x3A4, 0x3C4, 0x424, 0x629, 0x76C**.

~~No code or template in any gen1 image transmits 0x204, 0x264, 0x504 or 0x50A.~~ **Corrected (6 Dec 2026):**
**0x204 and 0x264 are transmitted** (built on CPU2, sent by CPU1, see §6.1). 0x504 = boot/updater ID only.
0x50A = not a PCS frame. `[C]`

| ID | Handler | DLC | Decoded? | Key fields / scales |
|---|---|---|---|---|
| **0x2A4** temps | FUN_000907b9 | 8 | **yes `[C]`** | 5× signed-11 temps at bits 0-10/11-21/22-32/33-43/44-54 = **(T−40)×10 → 0.1 °C/bit, +40 offset**; bits 55-63 unsigned-9 ×3.4067 → **0.2935/bit** (repo DCDCBTemp matches) |
| **0x364** | FUN_000944fe | 4 (capture 2) | **yes `[C]`** | w0 b0-8 u9 ×10 → 0.1/bit; w0 b9-15 u7 ×1; w1 b0-1 enum; w1 b2-12 signed-11 (T−40)×10 → 0.1 °C/bit +40. Field meanings `[H]`. **Missing from repo.** |
| **0x3C4** | FUN_0008f604 | 8 | **structure `[C]`** | Page-multiplexed (byte0 = page id: 0A,0B,0D,10,11,12,14,19,1A,1B,1D,1E,FF). ID/version/serial pages `[I]`. Nothing to scale. **Missing from repo.** |
| **0x424** alert log | FUN_000970a5 | 8 | **yes `[C]`** | byte0 = alert index (1…0x77); for 0x1E: byte2 b0-2 = type (1 short/2 long), bytes3-4 = offending ID (LE). Repo handle424 matches. |
| **0x3A4** alert matrix | FUN_00097065 / FUN_0008fb12 | 8 | **yes `[C]`** | byte0 b0-3 = alert page (repo matches). |
| **0x2B4** | FUN_000912eb | 6 | **yes `[C]`** | 13b u ×100 (0.01/bit) / 14b u ×10 (0.1/bit) / 13b signed ×10 (0.1/bit). DC-DC rail-style status. **New (not in repo or capture).** |
| **0x234** | (mux packer) | — | partial | New mux frame not in repo/capture. `[C]` present |
| **0x224** DC-DC info | FUN_0008f759 / FUN_000919f2 | 8 | **partial `[C]`** | w0 bit15 = fault flag (matches repo); w0 b10-14 = 5-bit sub-state (matches). State enum (4 = HV active) preset by frame-variant templates, not re-derived `[I]`. Current field `[H]`. No 12 V field located. |
| **0x2C4** logging | FUN_0008c934 etc. | 8 | **partial `[C]`** | byte0 low-5-bits = page. One page confirms LV = 10-bit ×25.6 at bits 5-14 (= repo's ×0.0390625). Other pages not enumerated. |
| **0x76C** debug | 4 packers | 8 | no | byte0 = mux; not decoded. |
| **0x204** charge status | CPU2 builder, relayed by CPU1 FUN_00099ec5 (2026) / FUN_000974d2 (2019) | 8 | **yes `[C]`** | see §6.1. 100 ms. |
| **0x264** line status | CPU2 builder, relayed by CPU1 FUN_00099eb8 (2026) / FUN_000974c5 (2019) | 6 | **yes `[C]`** | see §6.1. 100 ms. Matches repo handle264. |
| 0x504 | boot / updater image | 8 | — | Boot ID frame, once per power-up; not from the application. `[C]` absent from app, `[I]` role |
| 0x50A | **not a PCS frame** | — | — | In no PCS image (app, boot or updater); also in HV-controller-only logs. `[C]` |

### 6.1 0x204 / 0x264 — built on CPU2, sent by CPU1  `[C]` (2019 and 2026)

How it works: CPU2 keeps both frames in RAM (2019: 0xFB48 = 0x204, 0xFB50 = 0x264; 2026: 0xFBC0 / 0xFBC8) and
publishes a pointer directory in CPU2→CPU1 MSGRAM (0x3FA00, marker 0xFA5F). CPU1 copies the directory and sends
both frames in the same task as 0x224 (2026 FUN_000912eb, 2019 FUN_0008faf2), i.e. every **100 ms**
(capture: 182 × 0x204 and 182 × 0x264 against 183 × 0x224).

**0x204 — PCS charge status, DLC 8** (2019 CPU2 FUN_00087cb7). Little-endian bit numbering, byte n = bits 8n..8n+7.

| Bits | Field | Encoding |
|---|---|---|
| 0-3 | **charger main state** | 4-bit enum (repo: 0 init, 1 idle, 2 startup, 3 wait line V, 4 qualify, 5 enable, 7 shutdown, 8 faulted, 9 clear faults `[I]`) |
| 4-5 | **charge-enable state** | 2-bit (repo: 0 standby, 1 blocked, 2 enabled, 3 faulted `[I]`) |
| 6-7 | grid config | 2-bit (repo: 0 none, 1 single, 2 three phase, 3 delta `[I]`) |
| 8-10 | per-phase flags | 3 booleans `[I]` meaning |
| 16-23 (byte2) | power value | 0.1 kW/bit `[C]` scale, meaning `[H]` |
| 24-31 (byte3) | power value | 0.1 kW/bit (repo ChgPavail `[I]`) |
| 32-55 (bytes4-6) | three per-phase values | 0.1/bit, probably line current in A `[I]` |
| 59-60 (byte7 bits3-4) | **hardware-type constant** | fixed per build: A1 = 0, A2 = 1, A3 = 2 (repo: 48 A single / 32 A single / three phase `[I]`) |

**0x264 — PCS line status, DLC 6** (2019 CPU2 FUN_00088cf6). Matches the repo's handle264 bit for bit.

| Bits | Field | Scale |
|---|---|---|
| 0-13 | AC voltage | × 0.033 V/bit |
| 14-22 | line current | × 0.1 A/bit |
| 24-31 | power | × 0.1 kW/bit |
| 32-41 | AC current limit | × 0.1 A/bit |

**Controller gate:** wait for **0x204 bits 0-3 (main state) and bits 4-5 (charge-enable state)** before
requesting power. This replaces any earlier "use 0x224 as a stand-in" advice.

---

## 7. PCS firmware structure

- **Dual TI C28x, plaintext `[C]`** (entropy 6.6–6.9; many LRETR/LCR). Decompiled cleanly.
- **CPU1 @0x88000** = all CAN + Com/PDU + supervisor/scheduler. **CPU2 @0x82000** = power stage; no CAN
  controller access, but it builds the 0x204/0x264 contents that CPU1 sends (§6.1). `[C]`
- **CPU2 is dense with power-electronics math** (2π, √3, 1/π → PLL / Clarke–Park / PWM) → PFC + isolated
  DC-DC charger. `[I]` (strong).
- Setpoints cross **CPU1 → CPU2 via MSGRAM 0x3FC00.** `[C]` address / `[I]` role.
- **HV voltage interlocks (CPU2):** discrete thresholds **300 / 305 / 344 / 400 / 465 / 470 / 490 V**;
  **490 V acts as an over-voltage cutoff** (forces output disable). `[C]` the compares / `[I]` meaning. A
  near-zero-current precondition (`|I| < 0.1`) gates re-enable. `[I]`
- **Over-temperature derate (CPU2):** hysteresis **trip 70 °C / clear 65 °C.** `[C]` thresholds / `[I]` meaning.
- **12 V DC-DC regulation loop not positively located** in this pass (the "15.0" compares on CPU1 are message
  rolling counters, not a 12 V setpoint). `[H]` — confirm before relying on any 12 V behaviour.

---

## 8. STOP / UNTOUCHED — what was NOT analysed  `[C]`

- **Gen2 PCS (Arm) images are signed** — 35-segment Arm images with a **64-byte signature trailer at
  0xFFFFFFC0**. **Not analysed, not verified, not bypassed.**
- **`pcs2` PCBA_33_UP has a high-entropy segment (entropy 7.88) at 0x70035428** that is likely
  **encrypted or compressed**, plus an **X.509 DER certificate** blob. **Not analysed, not decrypted.**
- No signature check was bypassed anywhere.
- **This document contains nothing about immobiliser, seed/key, ISN, module unlocking, or image extraction.**
  All work was read-only on owned firmware.

---

## 9. Confidence summary

- `[C]` dual-C28x + load addresses; plaintext gen1; CAN on CPU1 / DCAN-B only; 0xA5235 config fields;
  RX router accept list; the 0x2B2 / 0x333 / 0x3B2 DLC rules and the 0x2B2 scale/enable-bit; the dead-ID set;
  the decoded TX scales marked above; gen2 signed + pcs2 high-entropy flags.
- `[I]` 500 kbit/s (200 MHz clock assumption); kW unit of 0x2B2; enable polarity; core role split; interlock
  meanings; that Damien's unit is older firmware.
- `[H]` loss-timer tick period; 0x364/0x224 field meanings; exact 12 V DC-DC loop location.

---

## 10. 2019.36.2.1 package — which build matches Damien's units  (added 6 Dec 2026)

Package: `2019.36.2.1`, 11 gen1 variants (311, 312, 321, 322, 411, 421, 431, 511, 512, 521, 531), plaintext
(same container format, entropy 6.6-6.9, ends in a CRC with no signature block). Read-only analysis, as above.

What differs from 2026 `[C]`:
- RX DLCs (§4.1): 0x2B2 = 5, 0x333 = 4, 0x3B2 = 8. 0x2B2 power = unsigned-16 × 0.001.
- TX: 0x224/8, **0x254/5** (DC-DC rail status: LV 0.039 V/bit, HV 0.146 V/bit, current 0.1 A/bit), 0x2A4/8,
  0x2C4/8, **0x364/2**, 0x3A4/8, 0x3C4/8, 0x424/8, 0x629/8, 0x76C/8, plus 0x204/8 and 0x264/6 from CPU2.
  No 0x234 or 0x2B4.
- RX accept list: 15 IDs (0x13D, 0x214, 0x22A, 0x25D, 0x2B2, 0x321, 0x333, 0x3A1, 0x3B2, 0x432, 0x51E, 0x545,
  0x628, 0x70D, 0x7DF). Same CAN timing as 2026 (prescaler 25 / TSEG1 13 / TSEG2 2 / SJW 1 → 500 kbit/s `[I]`).

Unit identification:

| Capture field | Bench unit (`pcs_msgs_only`, IPC logs) | 2020/2022 logs unit |
|---|---|---|
| 0x204 byte7 hardware constant `[C]` | 0 → A1 | 2 → A3 |
| 0x264 AC current limit `[C]` | 48.0 A | 16.0 A |
| 0x504 bytes 2-3 `[I]` | 04 01 → P4 / A1 | 05 03 → P5 / A3 |

- **Bench unit = variant 411 (P4/A1, 48 A single phase)**, the only P4/A1 build. High confidence (three
  independent fields agree). `[I]`
- **2020/2022 logs unit = variant 531 (P5/A3, three phase).** `[I]`
- **Neither unit runs 2019.36.2.1.** That build sends 0x254 every time it sends 0x224; both units send 0x224 but
  never 0x254 (or 0x2B4). So their firmware is **most likely older than 2019.36** (medium-high confidence). `[I]`
- Even so, the 2019 builds are far closer to his units than any 2026 image: the DLC table, 0x364 at DLC 2, the
  0x2B2 scale, and the 0x204/0x264 layouts all match.
- **To pin the exact version:** read the 0x3C4 version/ID pages from a bench capture (read-only, no TX needed).
- Note on the repo's 3↔5 adaptation (`ProcessCANRat`): firmware alert type 1 = too short, type 2 = too long.
  The repo takes the correct action (type 2 → short/DLC 3, type 1 → long/DLC 5), but its comments describe
  the two types the other way round.
