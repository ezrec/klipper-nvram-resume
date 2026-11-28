# klipper-nvram-resume

Power-loss recovery for [Klipper](https://www.klipper3d.org/) that doesn't trust the SD card.

Most Klipper power-loss scripts save progress to a file on the host's SD card, typically once per layer. That file is the first thing to suffer when the power drops mid-write. This module keeps its state in a small **I2C FRAM** (or EEPROM) on the host instead:

- **No UPS, no power-fail sensing:** progress is written once a second, all the time. FRAM keeps data unpowered and is rated for about 10¹² writes.
- **Offset of what actually ran:** the saved file offset only advances once the moves before it have *executed*, not merely been read ahead by Klipper. A resume repeats at most about a second of printing and skips nothing.
- **Klipper's live state, not a re-parse of the G-code:** position, heater targets, fan, speed and flow factors (`M220`/`M221`), pressure advance, acceleration and the gcode Z offset are stored with each offset. Changes made from Mainsail or Fluidd survive a resume too.
- **Torn writes can't produce a wrong state:** every record carries a CRC32. A write cut short by the outage is simply invalid, and recovery uses the record before it.

> **Status:** early. The storage layer is covered by tests that cut power after every byte of every write sequence. The Klipper side hasn't been through a real power cut yet; see [Testing](#testing).

## What happens at power-up

When Klipper comes up with a print still recorded (after a power cut, a Klipper restart or a crash alike; to stop a print, cancel it), the module compares the bed's *current* temperature with an adhesion threshold for the print's filament:

- **Bed still warm enough** (a short outage), it runs `resume_gcode`:
  1. Heat the bed, then the hotend.
  2. Home. With the default `home_axes: xy`, it trusts the recorded Z (`SET_KINEMATIC_POSITION`), lifts 2 mm and homes X and Y only. With `home_axes: xyz` (deltas, Z-max endstops) it homes everything.
  3. Restore fan, speed and flow factors, pressure advance and acceleration.
  4. Come back down to 2 mm above the recorded Z, move to the recorded X/Y, lower to Z, and continue the file from the saved offset.
- **Bed too cold** (the part has probably let go), it runs `abort_gcode`:
  1. Heat the nozzle to free it from the plastic.
  2. With `home_axes: xy`, lift 10 mm and home X and Y (Z is never homed into the print). With `xyz`, home everything.
  3. Turn the heaters off and forget the print.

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

Make sure `i2c-dev` loads at boot (`echo i2c-dev | sudo tee /etc/modules-load.d/i2c-dev.conf`) and that the Klipper user is in the `i2c` group. The module talks to `/dev/i2c-1` directly and needs no kernel driver or Python packages. At 400 kHz each one-second update blocks Klipper's reactor for about 1.6 ms.

## Install

```sh
cd ~
git clone <this repo> klipper-nvram-resume
~/klipper-nvram-resume/install.sh      # symlinks nvram_resume.py into ~/klipper/klippy/extras
sudo systemctl restart klipper         # a plain RESTART keeps old Python modules loaded
```

`install.sh` also adds the symlink to `~/klipper/.git/info/exclude`, so the Klipper checkout stays clean. Re-run it if a Klipper re-clone drops the link.

Add to `printer.cfg`:

```ini
[nvram_resume]
adhesion: PLA:40, PETG:55, PCTG:55, ABS:85, ASA:85
```

For updates through Moonraker, add to `moonraker.conf`:

```ini
[update_manager nvram_resume]
type: git_repo
path: ~/klipper-nvram-resume
origin: <this repo's URL>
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
#   Seconds between progress records.
#home_axes: xy
#   Axes homed at power-up. xy: Z isn't homed, and the recorded Z is
#   trusted (beds or gantries on lead screws, where homing Z would mean
#   probing into the print). xyz: home everything, for printers whose Z
#   homing moves away from the print (deltas, Z-max endstops). X and Y are
#   always homed by the default templates; see "Kinematics" below for the
#   printers they suit.
#adhesion: PLA:40, PETG:55, PCTG:55, ABS:85, ASA:85
#   Lowest bed temperature (C) at which a part of that filament type is
#   assumed to still be stuck. These defaults are guesses: calibrate them
#   from your bed's cooling curve.
#adhesion_margin: 15
#   For filament types not in the table: bed target minus this.
#resume_gcode:
#abort_gcode:
#   G-code templates run at power-up; see nvram_resume.py for the defaults.
```

The templates get `params` (floats): `X Y Z` (G-code coordinates), `EXTRUDER BED` (targets), `FAN` (0–1), `SPEED FLOW` (factors), `PA`, `ACCEL`, `Z_OFFSET`, plus `FILE`, `FILAMENT`, `OFFSET` and `HOME_AXES` (`xy` or `xyz`). The toolhead's real Z is `Z + Z_OFFSET`. A custom `resume_gcode` must end with `NVRAM_RESUME_CONTINUE`, which restarts the file at the offset. A custom `abort_gcode` should call `NVRAM_RESUME_CLEAR`.

Example override, parking at a fixed spot and switching off a relay-controlled bed:

```ini
abort_gcode:
    M109 S{params.EXTRUDER}
    SET_KINEMATIC_POSITION Z={params.Z + params.Z_OFFSET} SET_HOMED=Z
    M83
    G1 E-5 F1800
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
- `NVRAM_RESUME_CONTINUE` is used by `resume_gcode`.

## Requirements and limits

- **No Z hop in the slicer.** Z must only change at layer changes, so the recorded Z is where the nozzle physically was. No vase mode.
- **Relative extrusion (`M83`).** The E position isn't recorded.
- **With `home_axes: xy`, the Z axis must hold its position unpowered** (typical for lead screws). The steppers snapping to a full step on power loss is well under a layer height on common lead screws. With `xyz`, Z homing must move away from the print.
- **One extruder and a `[heater_bed]`.**
- **Excluded objects** (`EXCLUDE_OBJECT`) aren't restored.
- **The adaptive mesh doesn't survive a reboot.** The default resume loads the `default` mesh profile if there is one. Setting `fade_end` (e.g. 10 mm) in `[bed_mesh]` makes that irrelevant beyond the first few millimetres.
- **Filenames up to 1 KB.**

## Kinematics

The default `resume_gcode` and `abort_gcode` assume that X and Y can always be homed safely once the nozzle has moved 2–10 mm in +Z, and that +Z moves the nozzle away from the print.

- **Cartesian, CoreXY, CoreXZ, IDEX and bed-slingers** (`home_axes: xy`): supported. On a bed-slinger, homing Y slides the part under a nozzle that's already 2 mm above its top layer. That's no different from a travel move during printing, and Y must be homed anyway, because a belt-driven bed doesn't hold its position unpowered.
- **Deltas and printers with Z-max endstops** (`home_axes: xyz`): supported. Homing moves the nozzle away from the print. The resume then comes down to 2 mm above the recorded Z before moving in X/Y, so a delta doesn't move sideways near the top of its travel, where its reach is limited.
- **Belt printers** (Z is the belt): the moves themselves are fine, since +Z advances the belt and carries the newest layer away from the nozzle. The belt can't be homed, so use `home_axes: xy`. However, belt printers usually have a `[homing_override]` with `set_position_z`, and Klipper applies that on every `G28`, `G28 X Y` included. The recorded Z would be overwritten and the final move back to it would roll the belt by the whole print. The module detects `set_position_z` and **disables the default resume**: it logs why and runs only the abort, which lifts before homing and then clears Z homing. To resume on such a printer, write a `resume_gcode` that homes X and Y without going through that override, for example `G28` replaced by your own homing moves, then `SET_KINEMATIC_POSITION Z={params.Z + params.Z_OFFSET}` *after* homing. Any other printer whose `homing_override` uses `set_position_z` is treated the same way.
- **Polar printers:** not supported. The bed's rotation has no endstop and doesn't hold its position unpowered, so it can be neither homed nor trusted.

## Record format

All integers are little-endian, and every record ends in a CRC32 (zlib) of the bytes before it. Reserved bytes are written as zero.

**Print record** at `0x0000`, written when a print starts and when it ends, never on a resume:

| Bytes | Field |
|---|---|
| 4 | magic `PLR4` |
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
| 9 | reserved (3 bytes) |
| 12 | `x y z extruder bed fan speed flow pa accel z_offset` (11 × f32) |
| 56 | reserved (4 bytes) |
| 60 | CRC32 |

The newest record is the valid one with the highest `age`, and the next write goes into the slot after it. Records with `age >= start_age` belong to the recorded print, and one is used only if its offset lands on a line start in the file. Each write commits on its last CRC byte, so a power cut leaves the state either as it was before the write or as it is after it.

## Testing

```sh
python3 test_nvram_resume.py
```

The test cuts power after every possible byte of each write sequence: a progress record (with the ring empty and wrapped), starting a new print over a cleared or a leftover record, clearing, resuming, and 32-byte EEPROM page splits. In each case it checks that a rebooted reader sees exactly the state before the write or the state after it, never a mix. It also flips every byte of a record and renders the default templates.

Hardware checklist for a new printer:
1. Z hold (`home_axes: xy` only): move to a known height, cut mains for 30 s, and check the height with a feeler gauge.
2. Short outage: unplug mid-print for about 10 s; expect a resume with aligned layers.
3. Long outage: unplug until the bed is below the threshold; expect nozzle heat, XY home, and the heaters off.
4. Log the bed's cooling curve during step 3 and tune `adhesion`.

## License

MIT. See [LICENSE](LICENSE).
