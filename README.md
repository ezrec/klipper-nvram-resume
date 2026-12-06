# klipper-nvram-resume

Power-loss recovery for [Klipper](https://www.klipper3d.org/) that doesn't trust the SD card.

Most Klipper power-loss scripts save progress to a file on the host's SD card, typically once per layer. That file is the first thing to suffer when the power drops mid-write. This module keeps its state in a small **I2C FRAM** (or EEPROM) on the host instead:

- **No UPS, no power-fail sensing:** progress is written once a second, all the time, and again as soon as each Z change has run. FRAM keeps data unpowered and is rated for about 10¹² writes.
- **Offset of what actually ran:** the saved file offset only advances once the moves before it have *executed*, not merely been read ahead by Klipper. A resume repeats at most about a second of printing and skips nothing.
- **Z you can trust:** every Z change is recorded straight away: upward ones the moment the move finishes, downward ones just before the move starts. So the recorded Z is the nozzle's real height unless the power fails during a Z move, and even then it's never above the nozzle: the worst case is a resume that prints a little high, never one that drives into the part. That's what lets the example macros skip homing Z.
- **Klipper's live state, not a re-parse of the G-code:** position, heater targets, fan, speed and flow factors (`M220`/`M221`), pressure advance, acceleration and the gcode Z offset are stored with each offset. Changes made from Mainsail or Fluidd survive a resume too.
- **Torn writes can't produce a wrong state:** every record carries a CRC32. A write cut short by the outage is simply invalid, and recovery uses the record before it.

> **Status:** early. The storage layer is covered by tests that cut power after every byte of every write sequence. Real power cuts have been tested on one printer so far: a CoreXY whose Z holds still unpowered (see [Tested on](#tested-on)). Other kinematics are untested.

## What happens at power-up

When Klipper comes up with a print still recorded (after a power cut, a Klipper restart or a crash alike; to stop a print, cancel it), the module compares the bed's *current* temperature with an adhesion threshold for the print's filament:

- **Bed still warm enough** (a short outage), it runs your `NVRAM_RESUME_BED_WARM` macro. The example macro:
  1. Heats the bed, then the hotend.
  2. Trusts the recorded Z (`SET_KINEMATIC_POSITION`), lifts 2 mm and homes X and Y only.
  3. Restores fan, speed and flow factors, pressure advance and acceleration.
  4. Comes back down to 2 mm above the recorded Z, moves to the recorded X/Y, lowers to Z, restores absolute extrusion and the E position (`M82`, `G92 E`) and relative moves (`G91`) if the print was using them, and continues the file from the saved offset (`NVRAM_RESUME_PRINT`).
- **Bed too cold** (the part has probably let go), it runs your `NVRAM_RESUME_BED_COLD` macro. The example macro:
  1. Heats the nozzle to free it from the plastic.
  2. Lifts 10 mm and homes X and Y (Z is never homed into the print).
  3. Turns the heaters off and forgets the print (`NVRAM_RESUME_CLEAR`).

Both macros get the recorded state as parameters, so what recovery actually does is ordinary G-code macros you can read and change, with no Python involved. If the macro isn't defined, the module says so and keeps the record.

The thresholds come from the `adhesion` table, keyed by the `filament_type` that OrcaSlicer, PrusaSlicer, SuperSlicer and Bambu Studio write at the end of the G-code. Unknown types use the bed target minus `adhesion_margin`.

## Hardware

Any I2C FRAM with 16-bit addressing and at least 32 KB, for example the [Adafruit I2C FRAM breakout #1895](https://www.adafruit.com/product/1895) (Fujitsu MB85RC256V). A 32 KB I2C EEPROM such as the 24LC256 also works; set `page_size`. Wear leveling spreads the writes over 256 slots, which gives a 1 M-cycle EEPROM about 8 years of continuous printing at one write per second.

Wiring on a Raspberry Pi (3.3 V I2C, no level shifting):

| FRAM | Pi header |
|---|---|
| VCC | pin 1 (3V3) |
| SDA | pin 3 (GPIO2) |
| SCL | pin 5 (GPIO3) |
| GND | pin 6 |

Enable I2C at 400 kHz in `/boot/firmware/config.txt`, then reboot:

```
dtparam=i2c_arm=on
dtparam=i2c_arm_baudrate=400000
```

Leave WP unconnected, or tie it low. Wired to a Pi GPIO, it must be driven low from boot (e.g. `gpio=4=op,dl` for GPIO4): the Pi's default pull-ups on GPIO0–8 overpower the breakout's pull-down, and a write-protected FRAM NAKs every write (`[Errno 121] Remote I/O error`) while reads still work.

Make sure `i2c-dev` loads at boot (`echo i2c-dev | sudo tee /etc/modules-load.d/i2c-dev.conf`) and that the Klipper user is in the `i2c` group. The module talks to `/dev/i2c-1` directly and needs no kernel driver or Python packages. At 400 kHz each one-second update blocks Klipper's reactor for about 1.6 ms.

## Install

```sh
cd ~
git clone https://github.com/ezrec/klipper-nvram-resume.git
~/klipper-nvram-resume/install.sh      # symlinks nvram_resume.py into ~/klipper/klippy/extras
sudo systemctl restart klipper         # a plain RESTART keeps old Python modules loaded
```

`install.sh` also adds the symlink to `~/klipper/.git/info/exclude`, so the Klipper checkout stays clean. Re-run it if a Klipper re-clone drops the link.

Copy the example macros next to `printer.cfg` (a copy, not a link: they're yours to adapt), then add to `printer.cfg`:

```sh
cp ~/klipper-nvram-resume/nvram_resume_macros.cfg ~/printer_data/config/
```

```ini
[include nvram_resume_macros.cfg]

[nvram_resume]
adhesion: PLA:40, PETG:55, PCTG:55, ABS:85, ASA:85
```

For updates through Moonraker, add to `moonraker.conf`:

```ini
[update_manager nvram_resume]
type: git_repo
path: ~/klipper-nvram-resume
origin: https://github.com/ezrec/klipper-nvram-resume.git
primary_branch: main
managed_services: klipper
```

Without the memory chip the module logs `nvram_resume: no memory at i2c-1 0x50 ... disabled` and does nothing.

## Configuration

```ini
[nvram_resume]
#i2c_bus: 1
#i2c_address: 0x50
#page_size: 0
#   0 for FRAM. For an EEPROM, its page size (64 for a 24LC256): writes are
#   split at page boundaries and wait out each page's write cycle.
#period: 1.0
#   Seconds between progress records. Z changes are also recorded as
#   soon as they've run, whatever the period.
#adhesion: PLA:40, PETG:55, PCTG:55, ABS:85, ASA:85
#   Lowest bed temperature (C) at which a part of that filament type is
#   assumed to still be stuck. These defaults are guesses: calibrate them
#   from your bed's cooling curve.
#adhesion_margin: 15
#   For filament types not in the table: bed target minus this.
```

## Macros

At power-up the module runs `NVRAM_RESUME_BED_WARM` or `NVRAM_RESUME_BED_COLD` with these parameters, all numbers:

| Parameter | Value |
|---|---|
| `X` `Y` `Z` | G-code position |
| `EXTRUDER` `BED` | target temperatures |
| `FAN` | part fan, 0–1 |
| `SPEED` `FLOW` | `M220`/`M221` factors (1 = 100 %) |
| `PA` | pressure advance |
| `ACCEL` | max acceleration |
| `Z_OFFSET` | `SET_GCODE_OFFSET` Z; the toolhead's real Z is `Z + Z_OFFSET` |
| `E` | G-code E position |
| `ABSOLUTE_COORDINATES` | 1 for absolute moves (`G90`), 0 for relative (`G91`) |
| `ABSOLUTE_EXTRUDE` | 1 for absolute extrusion (`M82`), 0 for relative (`M83`) |

Parameters arrive as strings, as with any macro: use `params.Z|float` for arithmetic. `NVRAM_RESUME_BED_WARM` must end with `NVRAM_RESUME_PRINT`, which continues the file at the recorded offset. `NVRAM_RESUME_BED_COLD` should call `NVRAM_RESUME_CLEAR`. Neither is called for you, so a macro can decide not to, for instance clearing from `BED_WARM` when a check fails, or skipping the clear to [rescue a print by hand](#rescuing-a-print-by-hand). If a recovery macro finishes (or fails) without calling either one, the module says so on the console: the record is kept and recovery runs again at the next Klipper start.

[`nvram_resume_macros.cfg`](nvram_resume_macros.cfg) is the example to start from. It suits printers whose Z axis holds still unpowered; for other kinematics see [Kinematics](#kinematics). Typical changes are a fixed parking spot, a purge before continuing, or switching off a relay-controlled bed:

```ini
[gcode_macro NVRAM_RESUME_BED_COLD]
gcode:
    {% set z = params.Z|float + params.Z_OFFSET|float %}
    M109 S{params.EXTRUDER}
    M83
    G1 E-5 F1800
    SET_KINEMATIC_POSITION Z={z} SET_HOMED=Z
    G91
    G1 Z10 F600
    G90
    G28 X Y
    G1 X0 Y0 F6000
    SET_KINEMATIC_POSITION CLEAR_HOMED=Z
    TURN_OFF_HEATERS
    M81
    NVRAM_RESUME_CLEAR
```

Commands:
- `NVRAM_RESUME_STATUS` shows the stored print record and its newest progress records.
- `NVRAM_RESUME_CLEAR` forgets the recorded print.
- `NVRAM_RESUME_PRINT` continues the recorded print from the recorded offset; `NVRAM_RESUME_BED_WARM` ends with it. It works from the stored record whenever no print is running, so also after `BED_COLD` or a restart. It never homes: with any axis unhomed it refuses and explains how to home safely, including the `SET_KINEMATIC_POSITION` for the recorded Z.

### Rescuing a print by hand

If the part has let go but can be fixed (taped or glued back down), keep the record and continue it yourself:

1. Have `NVRAM_RESUME_BED_COLD` leave the record alone: don't call `NVRAM_RESUME_CLEAR` from it, or call it only under some condition. The module then warns that the record is kept, which here is what you want.
2. Fix the part, heat the bed and the nozzle, and restore the fan, flow and pressure advance as you want them. `NVRAM_RESUME_STATUS` shows the recorded values.
3. Home X and Y, and set Z from the record (`SET_KINEMATIC_POSITION Z=<z + z_offset> SET_HOMED=Z`), or home Z if that's safe on your printer. If the cancel macro cleared Z homing, set it again.
4. Run `NVRAM_RESUME_PRINT`.

## Requirements and limits

- **No Z hop in the slicer, if your macros trust Z** (the example macros: Cartesian, CoreXY, bed-slingers). A power cut during a Z move leaves the nozzle up to that move's height *above* the recorded Z, so the resume prints that much too high: never into the part, but the print is lost. Layer changes are short and rare, but every hop adds such a window (on a test print with 2 mm hops at 10 mm/s, about half of each short travel). If your macros home Z instead (deltas, Z-max endstops), Z hop is fine.
- **No vase mode.** Z changes continuously, so there's never a moment when the recorded Z is exact.
- **With the example macros, the Z axis must hold its position unpowered** (typical for lead screws). The steppers snapping to a full step on power loss is well under a layer height on common lead screws.
- **X/Y homing must give the same coordinates wherever it starts.** The resume re-homes X and Y from wherever the print stopped, while the print's own coordinates come from wherever `PRINT_START` homed. If homing X gives a different result depending on Y (or Y on X), every layer after the resume is shifted by the difference. On a CoreXY this is usually unequal belt tension or a belt not running parallel to its rail; one test printer was off by up to 2 mm across the bed. Check yours with `homing_test.py` (see [Testing](#testing)).
- **One extruder and a `[heater_bed]`.**
- **Excluded objects** (`EXCLUDE_OBJECT`) aren't restored.
- **Macros called from the file** (e.g. `M600` for a filament change): a power cut while one is running resumes after it, not in the middle or before it.
- **The adaptive mesh doesn't survive a reboot.** The example resume loads the `default` mesh profile if there is one. Setting `fade_end` (e.g. 10 mm) in `[bed_mesh]` makes that irrelevant beyond the first few millimetres.
- **Filenames up to 1 KB.**

## Kinematics

The example macros assume that Z holds still unpowered and that X and Y can be homed safely once the nozzle has moved 2–10 mm in +Z.

- **Cartesian, CoreXY, CoreXZ, IDEX and bed-slingers:** use them as they are. On a bed-slinger, homing Y slides the part under a nozzle that's already 2 mm above its top layer. That's no different from a travel move during printing, and Y must be homed anyway, because a belt-driven bed doesn't hold its position unpowered.
- **Deltas and printers with Z-max endstops:** replace each block marked `home` in the macros with a plain `G28`. Homing moves the nozzle away from the print. The resume then comes down to 2 mm above the recorded Z before moving in X/Y, so a delta doesn't move sideways near the top of its travel, where its reach is limited.
- **Belt printers** (Z is the belt): +Z advances the belt and carries the newest layer away from the nozzle, so the lifts are fine, and the belt can't be homed: use the example macros, with homing moves that suit your printer.
- **Polar printers:** not supported. The bed's rotation has no endstop and doesn't hold its position unpowered, so it can be neither homed nor trusted.

## Record format

All integers are little-endian, and every record ends in a CRC32 (zlib) of the bytes before it. Reserved bytes are written as zero.

**Print record** at `0x0000`, written when a print starts and when it ends, never on a resume:

| Bytes | Field |
|---|---|
| 4 | magic `NvR1` |
| 4 | `start_age` (u32) |
| 16 | `filament` (ASCII, zero-padded) |
| 2 | filename length (u16, at most 1024) |
| n | filename (UTF-8, relative to the virtual_sdcard path; empty means no print) |
| 4 | CRC32 |

**Progress ring** at `0x0440`: 256 records of 64 bytes, written in turn.

| Offset | Field |
|---|---|
| 0 | `age` (u32), increasing by one per record |
| 4 | file offset (u40), the start of the first line whose moves hadn't finished executing |
| 9 | flags (u8): bit 0 absolute moves (`G90`), bit 1 absolute extrusion (`M82`); other bits zero |
| 10 | reserved (2 bytes) |
| 12 | `x y z extruder bed fan speed flow pa accel z_offset e` (12 × f32) |
| 60 | CRC32 |

The newest record is the valid one with the highest `age`, and the next write goes into the slot after it. Records with `age >= start_age` belong to the recorded print, and one is used only if its offset lands on a line start in the file. Each write commits on its last CRC byte, so a power cut leaves the state either as it was before the write or as it is after it.

## Testing

```sh
python3 test_nvram_resume.py
```

The test cuts power after every possible byte of each write sequence: a progress record (with the ring empty and wrapped), starting a new print over a cleared or a leftover record, clearing, resuming, and 32-byte EEPROM page splits. In each case it checks that a rebooted reader sees exactly the state before the write or the state after it, never a mix. It also flips every byte of a record and renders the example macros from the parameters the module passes, and runs `NVRAM_RESUME_PRINT` and the recovery start-up against fake Klipper objects (homing refusal, a running print, the missing-call warning). It drives the print-time side through fake toolhead and file objects too: a Z change upward is written as soon as its move has run (no sooner than 50 ms after the previous write) and one downward just before its move starts, X/Y moves and moves from outside the file aren't, and the recorded offset matches the recorded state whether a sample lands inside a file line or between lines. Finally, it runs the real I2C access code against a fake i2c-dev that, like Linux's, returns at most 8192 bytes per `read()`.

### Tested on

| Printer | Kinematics | Host, memory | Klipper | Result |
|---|---|---|---|---|
| Goliath (custom, 460×480×480) | CoreXY, lead-screw Z that holds unpowered | Raspberry Pi 5, Adafruit #1895 FRAM | v0.13.0-816 | Z hold, short outage (resumed, aligned layers, a blob at the stop point) and long outage (tested with a raised `adhesion` threshold) all pass. `adhesion` not yet calibrated from a cooling curve. |

Hardware checklist for a new printer:
0. Homing consistency (Cartesian and CoreXY): with all axes homed and the bed clear, run `python3 ~/klipper-nvram-resume/homing_test.py` on the printer host. It homes X at three Y positions and Y at three X positions, three times each (`--points 9` for a finer sweep), and reports where each endstop triggered, from the stepper motor counts. From one spot, a good switch repeats within about 0.05 mm; the overall spread should be about the same. If it reports more than 0.2 mm, fix the mechanics first: a resume will be off by that much.
1. Z hold (unless your macros home Z): move to a known height, cut mains for 30 s, and check the height with a feeler gauge.
2. Short outage: unplug mid-print for about 10 s; expect a resume with aligned layers.
3. Long outage: unplug until the bed is below the threshold; expect nozzle heat, XY home, and the heaters off.
4. Log the bed's cooling curve during step 3 and tune `adhesion`.

## License

MIT. See [LICENSE](LICENSE).
