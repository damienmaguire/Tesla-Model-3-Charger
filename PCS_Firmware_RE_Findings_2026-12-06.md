# Tesla Model 3 PCS (DC-DC + On-Board Charger) — Firmware RE Findings

**Date:** 2026-12-06  ·  **Scope:** owned firmware only, read-only analysis.
**Package:** `2026.26.6.5` service image, gen1 PCS (`PCS_DCDC_charger_*`).
**Authors:** Damien Maguire's open-source 8HP/EV-conversion effort (CAN side: "Fred"; handler/firmware side: "Ian").
**Confidence labels used throughout:** `[C]` = read directly from the firmware · `[I]` = inferred · `[H]` = hypothesis.

This document consolidates: `PCS_HANDLER_SCALES.md`, `PCS_COMMAND_STRUCTURE.md`, `HANDOFF_FRED.md`,
`FRED_PCS_CAN.md`, and the PCS firmware-structure notes. It reports what the firmware does; it contains
**nothing** about immobiliser, seed/key, ISN, module unlocking, or image extraction, and no encrypted or
signed region was decrypted or bypassed (see §8).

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
> - His capture contains TX IDs **0x204 / 0x264 / 0x504 / 0x50A**, and **none of the 12 images has any code
>   that transmits those**. `[C]`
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
- **CPU2** loads at **0x82000** — the **power stage**; it has **no CAN reference at all**.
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

### Faults (repo differs from THESE images) — but see §0 caveat

- **0x2B2 — charge power request — handler FUN_0009620a `[C]`**
  - **Requires DLC 7.** Shorter → rejected (alert type 1), does nothing. Longer → processed (alert type 2).
  - On rejection, the **loss timer** (supervisor FUN_0008cd68) zeroes the power request and clears the enable
    flag after ~10 ticks without an accepted frame. `[C]` sequence, tick period `[H]`.
  - **Scale = raw signed-16 × 0.0020000001** (constant 0x3B03126F) = **0.002 per bit** (repo uses 0.001).
    Unit (kW) is `[I]`.
  - **Enable = byte2 bit0** (word1 & 1). The repo sets byte2 bit1 (0x02), which reads as **NOT enabled** here. `[C]`
- **0x333 — handler FUN_00093cac — requires DLC 5** (repo sends 4 → rejected). `[C]`
- **0x3B2 — handler FUN_000971e0 — expects DLC 7** (repo sends 8 → processed, alert logged only). `[C]`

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

**No code or template in any gen1 image transmits 0x204, 0x264, 0x504 or 0x50A** — so no handler-level scale
can be given for those; the repo/capture decode is the only source and is not contradicted (see §0). `[C]`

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
| 0x204, 0x264, 0x504, 0x50A | **none found** | — | — | **No TX code in any gen1 image.** Capture-only (see §0). |

---

## 7. PCS firmware structure

- **Dual TI C28x, plaintext `[C]`** (entropy 6.6–6.9; many LRETR/LCR). Decompiled cleanly.
- **CPU1 @0x88000** = all CAN + Com/PDU + supervisor/scheduler. **CPU2 @0x82000** = power stage, no CAN. `[C]`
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
