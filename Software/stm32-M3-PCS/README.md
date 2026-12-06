# Tesla Model 3 PCS Controller Firmware

02/09/22: V1 of new firmware for STM32 based Tesla Model 3 PCS Controller.

V1.02: release of the `dev/pcs-fault-fixes` work described below (version string 1.02.R).

Dev branch `dev/pcs-dlc-357` (version string 1.03.D3, NOT a release, not yet bench or car tested): wider PCS firmware compatibility, a corrected DC-DC status (0x224) decode, and a fixed DC-DC restart check (for bench testing). See "Compatibility with newer PCS firmware" below.

28/11/26: `dev/pcs-fault-fixes` branch. Changes aimed at two long-standing field faults: the DC-DC dropping out on acceleration and regen, and charging sometimes stopping after a few hundred watt-hours. These fixes have been tested in Damien's car (December 2026). The fixed timings and limits in the code (DC-DC restart timings, the 50 V / 10 s AC-gone check, the 5 V no-current margin) are still estimates, not measured values.

The later commits on this branch also restart the DC-DC if it drops out without a fault bit (including while charging), and restart a charge that is still below the HV cut-off but has delivered no current for `nocurT` seconds (default 30).

# What changed

## Fault 1: DC-DC dropouts on acceleration and regen

The controller has no HV sensor of its own. It used to copy the PCS's HV reading back to the PCS, but that reading only arrives about every 2 seconds, and it could freeze for good (the page number was compared as a whole byte, so about 1 page in 7 was thrown away, and the backup page was switched off permanently after one good reading).

Now:

- The page number uses only the low 5 bits of byte 0. Page 4 is the main HV source. Page 6 is accepted only if its 12 V looks sane and its HV agrees with page 4 within 5 V.
- The backup page is no longer switched off for good. Readings must be a plausible HV voltage (0–550 V).
- If no 12 V reading comes from the PCS for 5 seconds, the controller uses its own 12 V measurement instead.
- `udcext` is an optional faster HV source (see below). If you map one onto it, that is sent to the PCS instead.
- The run/shutdown request and the charger and DC-DC enable bits in message 0x22A now follow the real pins, so they can no longer disagree. Drive mode used to claim the charger was enabled.
- The DC-DC state, sub-state and fault flag in message 0x224 are decoded. In drive mode only, if a fault lasts 1 second in a row, the DC-DC is switched off for 3 seconds (pin and CAN together), then switched back on, and we wait 10 seconds. At most 5 restarts in a row; the count clears after 60 seconds of healthy running, or when leaving drive mode. These timings are educated guesses.
- Drive_En and the charge enable input are filtered: they turn on after 2 readings and off after 5 (readings are 100 ms apart). A single noisy reading no longer shuts the PCS down and restarts it.

## Fault 2: charging stops after a few hundred watt-hours

- The cable-plug (proximity) signal is filtered: a change must last 3 readings (0.3 s). The charge enable input uses the same filter as above (off after 0.5 s).
- STOP is no longer a dead end, but an automatic restart is only allowed after the AC mains has actually gone. As soon as a restartable stop happens (enable lost, unplug, or no current), the controller drops to J1772 state B: `evseact_out` (PB15) and `acpres_out` (PA3) are cleared, and charge current is set to zero, while the PCS is kept awake and CAN is kept running. It then waits until the PCS reports a fresh `uac` below 50 V (message 0x264, not older than 1 s). The wait is at least 1 s, or 3 s for a no-current stop. If `uac` stays at or above 50 V, or the reading goes stale, for 10 s, it gives up: `laststop` becomes 7 (AcLive), the PCS is powered down, and there is no automatic restart. The 50 V and 10 s values are unmeasured guesses, fixed in the code, not parameters. The same AC-gone check applies to a manual (non-EVSE) input.
- If AC is confirmed gone and the inputs have been good for 5 seconds, the charger does a complete clean restart (HV on, precharge wait, PCS enable, CAN, charge). At most 5 automatic restarts per cable plug-in (spot value `chgrestart`); the count clears after 5 minutes of steady charging.
- If the charger is running, the station is allowing current, the pack voltage is still at least 5 V below `udclim`, and both `idc` and `iac` have been below 0.5 A for `nocurT` seconds (default 30), the controller drops to state B, asks the PCS to shut down over CAN (message 0x22A), waits for AC to go (at least 3 s), then runs the same clean start. This is meant to catch a charge that quietly stops after a few hundred watt-hours. Set `nocurT` to 0 to turn this off. The 5 V margin is there so an end-of-charge taper is not mistaken for a stall.
- Over-voltage (battery full) and the time limit deliberately stay stopped. They are not restarted automatically. The PCS has no voltage control of its own, so auto-restarting would defeat end-of-charge.
- The over-voltage check now counts only new HV readings from the PCS (they arrive about every 2 seconds) and needs 3 in a row above `udclim`. A stale reading can no longer stop the charge, and no fresh reading for 5 seconds means no decision.
- Pilot (EVSE) current uses the standard formula: duty % × 0.6 (it was × 0.6667, about 11% too high), plus the standard formula above 85% duty.
- `timedly = -1` (the stored default) no longer blocks charging forever.

## Minor fixes

- Message 0x3A1 (12 V target): the checksum is now calculated, and the message counter rolls 0–15, as the real car does.
- 12 V setpoint encoding: targets of 12.00–12.79 V were being sent as 14.56–15.35 V. That is fixed, and setpoints are rounded.
- Message 0x2B2: the “charger enabled” value 0x02 now goes in byte 2. It used to overwrite the low byte of the power request, so the request only changed in steps of 256 W, and byte 2 was left unset.
- Line current (`iac`) uses the right bit positions. The AC values keep their decimals.
- The alert log no longer writes past the end of its 10-entry array.
- The `state` labels now match the code. STOP is 7.

# New parameter and spot values

One new saved parameter was added. Existing settings stay valid; `nocurT` will come up at its default of 30 seconds.

| Name | ID | Type | Meaning |
|---|---|---|---|
| `nocurT` | 24 | Parameter | Seconds of no charge current before a clean restart. Default 30. Range 0–600. Set to 0 to disable. |
| `hvage` | 2051 | Spot | Seconds since the last good PCS HV reading (60 means none yet) |
| `udcext` | 2052 | Spot | Optional external HV voltage, in volts (see below) |
| `DCDCState` | 2053 | Spot | 0=Idle, 1=12vChg, 2=PchgStart, 3=Precharge, 4=HVactive, 5=Shutdown, 6=Error. Older PCS firmware only; reads 0 on newer firmware (see "DC-DC status message 0x224" below) |
| `DCDCSub` | 2054 | Spot | The DC-DC converter's state machine step, 0–17. Labels changed on `dev/pcs-dlc-357`, see "DC-DC status message 0x224" below |
| `DCDCFault` | 2055 | Spot | The PCS's own DC-DC fault flag, 0=Off, 1=On |
| `dcdcretry` | 2056 | Spot | How many DC-DC restarts have been tried this drive or charge |
| `laststop` | 2057 | Spot | Why the charge last stopped: 0=None, 1=EnableLost, 2=Unplugged, 3=OverVolt, 4=Timeout, 5=Fault, 6=NoCurrent, 7=AcLive |
| `chgrestart` | 2058 | Spot | Automatic charge restarts this cable plug-in (shared by enable, unplug and no-current restarts) |
| `zerocur` | 2059 | Spot | Seconds the charge has been sitting below the HV cut-off with essentially no current. Resets when current flows, or when the other stall conditions are not met. |

# Using an external HV voltage (`udcext`)

The PCS only reports its HV voltage about every 2 seconds, so a fast sag or rise on acceleration or regen can still leave the value we send to the PCS lagging. The only full fix is to feed in a faster HV measurement from the inverter, the BMS, or a shunt, over CAN.

Map that message onto `udcext` with the terminal `can` command, then save it so it survives a reboot:

```
can r udcext 546 0 16 0.1
save
```

The numbers after the name are, in order:

- CAN identifier, in decimal (546 is 0x222, used here only as an example — use your inverter's or BMS's real message)
- the first bit of the voltage field
- how many bits wide that field is
- the scale to volts. For a value already in whole volts, use 65536. For 0.1 V units, use 0.1, as in the example.

If the mapped value is at least 50 V, looks plausible, and CAN messages are still arriving, it is sent to the PCS instead of the PCS's own reading. If you do not map anything, `udcext` stays at 0 and nothing changes.

Useful commands:

```
can p
can d udcext
save
```

`can p` lists the current mappings. `can d udcext` removes this one.

# Things to check on first test

These fixes have been tested in Damien's car (December 2026), but the fixed timings and limits are still estimates. On a new install, please check:

- `hvage` stays under about 2.5 s while driving. If you have mapped `udcext`, confirm that the HV sent in 0x22A now follows your inverter or BMS, not the slower PCS reading.
- The DC-DC restart (on `dev/pcs-dlc-357` the "running" and "fault" checks were changed in 1.03.D3, see "DC-DC restart check" below): in V1.02 the bit positions and state meanings come from the public Tesla CAN database. The 1 s / 2 s / 3 s / 10 s timings and the “faulted” set (bit 15, state 6, sub-states 12, 13, 14 and 16) are inferred. Watch `DCDCState`, `DCDCFault` and `dcdcretry` on a hard pull, and also while charging if the DC-DC is enabled. A silent drop-out (state not 4, no fault bit) should now restart after 2 seconds, once the 10 second start-up grace has passed.
- A charge that stops sending current while still below `udclim`: watch `zerocur`, `laststop` (6 = NoCurrent), `chgrestart`, `idc` and `iac`. Confirm it does not restart when the pack is within 5 V of `udclim`, or when you set `nocurT` to 0. A no-current restart briefly turns the DC-DC off as well (a full 0x22A shutdown), so check the 12 V rail during that wait.
- Automatic charge restarts and alert 73 (`unexpectedAcInputVoltage`): on a restartable stop, confirm `evseact_out` and `acpres_out` go low immediately, `uac` falls below 50 V while CAN is still running, and only then the PCS enable drops. If `uac` stays high or stops updating, `laststop` should become 7 (AcLive) after 10 s and there should be no automatic restart. On a manual (non-EVSE) input the same AC-gone rule applies — if mains is hard-wired and never drops, the charger will not auto-restart.
- 12 V output, now that 0x3A1 has a valid checksum. The PCS may start following the `udcdc` parameter (default 14.0 V) where it may have been ignoring a bad checksum.
- Charging after the 0x2B2 fix: byte 2 is now 0x02 when charging, and the power request follows the ramp in 10 W steps instead of 256 W steps. This is one line to revert if charging misbehaves.
- A possible shutdown request in 0x22A for up to 100 ms when CAN first turns on, because the pins are set a tick later.
- After an automatic charge restart, the PCS must pass through “wait for AC” (CHG_STAT 3) after the CAN gap. That needs a real charge to confirm.
- Your EVSE's actual current limit should now match the reported `evselim`.

# Compiling

You will need the arm-none-eabi toolchain: https://developer.arm.com/open-source/gnu-toolchain/gnu-rm/downloads
On Ubuntu type

`sudo apt-get install git gcc-arm-none-eabi`

The only external depedencies are libopencm3 and libopeninv. You can download and build these dependencies by typing

`make get-deps`

Now you can compile stm32-<yourname> by typing

`make`

And upload it to your board using a JTAG/SWD adapter, the updater.py script or the esp8266 web interface.

This branch was built with arm-none-eabi-gcc 14.2.1 (14.2.1 was what was available; 10.3.1 was not). The build had no warnings with the Makefile's `-Wall -Wextra -pedantic`. No binaries are committed on this branch.

# Compatibility with newer PCS firmware (`dev/pcs-dlc-357`, not yet tested on a car)

Analysis of newer (2026) PCS firmware images (see `PCS_Firmware_RE_Findings_2026-12-06.md`) shows they are stricter about the length of some of our messages than the PCS that V1.02 was tested with. This branch lets one build work with both. **If your PCS behaves like the one V1.02 was tested on, nothing it receives changes.**

Damien's units belong to the older 2019 firmware family. Ian's later reading of the 2019 firmware package (December 2026) shows what that family expects: 0x2B2 = 5 bytes, 0x333 = 4 bytes, 0x3B2 = 8 bytes, and the PCS itself sends 0x364 as 2 bytes. Those are exactly the lengths V1.02 and this branch use, and the 0x2B2 power scale (unsigned, 1 W steps) matches too. A 2019 PCS rejects a shorter 0x2B2 with one "too short" alert, and still uses a longer one but raises one "too long" alert. So it stays at 5 bytes and never moves to 7.

Both the 2019 and the 2026 firmware send the charger status messages 0x204 and 0x264 every 100 ms. (An earlier note said the 2026 images could not send them; that was wrong, they are built on the PCS's second processor.) The controller's charge state machine waits on the 0x204 main state as before.

## How the controller finds out which PCS it has

Message 0x2B2 (the power request) starts at 5 bytes, as in V1.02. The PCS tells us if the length is wrong, with its own alert 0x1E ("CAN rationality"). The controller reacts one step at a time:

| PCS says about 0x2B2 | Controller does |
|---|---|
| nothing | stays as it is (5 bytes at start-up) |
| "too long" | 5 bytes becomes 3 bytes (as V1.02). A failed 7 byte try goes back to 5 |
| "too short" | 3 bytes becomes 5 bytes (as V1.02). If it is already 5 and the PCS still says "too short", it goes to **7 bytes** |

- It never goes above 7. If the PCS is still not happy at 7, it stays at 7.
- If a PCS says "too long" to the 7 byte frame, the controller goes back to 5, remembers, and does not try 7 again until the next power-up. So it cannot flip between 5 and 7 forever.
- After any change of length, alerts for the next 2 seconds are ignored when deciding whether to go to 7 (they were caused by the old length).
- The spot value `dlc2b2` shows the length currently used for 0x2B2 (3, 5 or 7). Use it to see what the controller decided.

## What changes only in the 7 byte ("newer PCS") mode

| Message | 3 / 5 byte mode (V1.02) | 7 byte mode |
|---|---|---|
| 0x2B2 power request | 3 or 5 bytes, power in 1 W steps, enable = byte 2 value 0x02 | 7 bytes, power in 2 W steps (signed 16 bit, capped at 32767), enable = byte 2 value 0x01 |
| 0x333 | 4 bytes | 5 bytes (5th byte 0) |
| 0x3B2 | 8 bytes | 7 bytes (same first 7 bytes) |

Those lengths and the 2 W step come from reading the newer PCS firmware. That the 2 W step is in watts, that byte 2 bit 0 means "enabled", and the zero 5th byte of 0x333 still need confirming on a real newer PCS.

## Other change

- The temperature readings from message 0x2A4 (`ChgATemp`, `ChgBTemp`, `ChgCTemp`, `DCDCTemp`, `PCSAmbTemp`) were decoded wrongly: every temperature below 40 C was 0.1 C too high (the value is a signed 11 bit number, only 10 bits were used), and the decimals were thrown away. Now they are exact to 0.1 C. These values are for display only, nothing in the controller uses them.

## DC-DC status message 0x224 (version 1.03.D2)

The decode of message 0x224 was checked against Ian's static reverse engineering of the PCS firmware (reading the firmware code, December 2026) and against the older PCS logs in `CAN_Logs/`. This only changes what the controller **displays**. Nothing it sends changes, and the DC-DC restart logic sees exactly the same values as in V1.02.

| Bits | Spot value | What it is |
|---|---|---|
| 0–1, 2–3, 4–5 | `DCDCStA`, `DCDCStB`, `DCDCStC` (new) | Three status fields: 0=Off, 1=Active, 2=Failed (the PCS gave up after too many retries) |
| 6–9 | `DCDCState` (unchanged) | Coarse state from the public Tesla CAN database. Filled in by older PCS firmware (1 while running, 6 after a fault). Never set by the newer firmware images, so it reads 0 there |
| 10–14 | `DCDCSub` (same bits, new labels) | The converter's real state machine step, 0–17. 0=Init, 1=Idle, 2=12 V support, 13=start or fault (see below), 14–17 are fault steps |
| 15 | `DCDCFault` (unchanged) | The PCS's own "DC-DC faulted" summary flag |
| 16–27 | `idcdc` (unchanged) | DC-DC output current, 0.1 A steps. Filled in by older PCS firmware; reads 0 on the newer images |
| 29–40 | `idcdclim` (new) | A current limit, 0.1 A steps. Reads 220.0 A while the DC-DC runs in the older logs, 0 when idle |

New spot value ids: `DCDCStA` 2061, `DCDCStB` 2062, `DCDCStC` 2063, `idcdclim` 2064.

Note on step 13: Ian's decode of the 2026 firmware calls it a fault step, but the older PCS logs show step 13 (with `DCDCState` 6) for exactly 1 second every time the DC-DC starts, just before step 2. So it is labelled `StartOrFault`.

## DC-DC restart check (version 1.03.D3, for bench testing)

In V1.02 the DC-DC restart only counted the DC-DC as running when `DCDCState` was 4 ("HV active"). No log in `CAN_Logs/` ever shows 4: a running DC-DC shows `DCDCState` 1 and `DCDCSub` 2. So with the DC-DC in `activate`, V1.02 could switch a healthy DC-DC off for 3 s up to 5 times after each start. The check now uses the state machine step (`DCDCSub`):

| What 0x224 shows | Treated as | Restart after |
|---|---|---|
| bit 15 (`DCDCFault`) set, or any of `DCDCStA/B/C` = 2 (Failed), or `DCDCSub` 16 or 17 | fault | 1 s |
| `DCDCSub` 2 to 10 with no fault, or `DCDCState` 1 or 4 | running | never |
| anything else (for example `DCDCSub` 1 idle, 12 mode change, 13 to 15), or no 0x224 for 1 s | not running | 2 s |

- Only step 2 has been seen running in real logs. Steps 3 to 10 are the other "output active" steps in Ian's decode and have never been seen; they are counted as running so that a working converter is never switched off because of a state we do not fully understand.
- Step 13 is not counted as a fault, because the older PCS shows it for 1 s at every start (see above). If it lasts 2 s, it is restarted.
- Step 12 (V1.02 counted it as a fault) is a short "mode change" step on the way back to idle. It now counts as "not running", so it is restarted only if it lasts 2 s.
- Everything else is unchanged: the 10 s grace after start, 3 s off, 10 s wait after a restart, at most 5 restarts in a row, and `dcdcretry`. Nothing that is transmitted changed.

## 0x204 charge enable state

New spot value `ChgEnStat` (id 2065), display only: 0x204 byte 0 bits 4–5, 0=Standby, 1=Blocked, 2=Enabled, 3=Faulted. In the logs it reads 2 for the whole time `CHG_STAT` is 6 (charging), and 3 when `CHG_STAT` is 8 (faulted). The controller does not act on it.

The bit positions of the status fields, the state step, the fault flag and the limit are certain for the decoded firmware. Their **meanings** (and the short state names) are best guesses from reading the code, not from watching a running unit. A running DC-DC in the older logs shows `DCDCSub` = 2 with `DCDCStB` = 1, which agrees with Ian's reading.

Ian's notes say the current is at bits 29–40 and bits 16–27 are always 0. That is true for the firmware images he read, but the older PCS logs (2019 and 2020 units) carry a changing current of about 5–17 A in bits 16–27 while bits 29–40 stay at 220.0. So `idcdc` still reads bits 16–27 and the 29–40 value is shown separately as `idcdclim`, so the controller works with both.

## Host test

`hosttest/run_hosttest.sh` compiles the real `PCSCan.cpp` from V1.02 and from this branch on a PC, replays the same situations (including a PCS that wants 3 bytes, one that wants 5, one that wants 7, and random alert storms) and compares every CAN frame that would be sent. The old-PCS situations are also run with real 0x224 frames arriving every 100 ms, to show the 0x224 decode cannot change what is sent. It also decodes 0x224 frames copied from `CAN_Logs/` (Damien's idle unit, running and faulted 2019/2020 units) plus a few made-up edge cases, and checks every value.

`hosttest/run_restart_replay.sh` runs the real DC-DC restart code from `main.cpp` (copied out of the file at test time) on a PC, and replays the 0x224 messages from the logs in `CAN_Logs/` through it with their real timing, plus a few made-up fault cases. A healthy unit must give no restarts and a real fault must give a restart. It runs V1.02 the same way for comparison. Nothing is transmitted.

## Known limits

- The 7 byte mode (2026 family) is untested on a real PCS.
- The DC-DC restart check is untested on a bench or car. Watch `DCDCSub`, `DCDCFault`, `DCDCStA/B/C` and `dcdcretry` on the bench with the DC-DC enabled: `dcdcretry` should stay 0 while the DC-DC runs normally.

