# Hotend Test Bench

BTT SKR Mini E3 V3.0 + Phaetus Rapido X + Phaetus Apus 2, run from this Mac over USB.

## Run it

1. **Flash once:** copy `firmware.bin` to a FAT32 microSD card (name must stay `firmware.bin`), put it in the board, power the board with 24 V, wait 15 s. The file is renamed `FIRMWARE.CUR` when it worked.
2. **Wire it** (power off): see the table below, or the picture guide in the page.
3. **Start:** double-click `Start Hotend Bench.command`. The page opens at <http://localhost:8123/> and connects to the board by itself.
4. In the page: **Step 1** check and calibrate the temperature sensor, **Step 2** PID tune, then heat and extrude.

Close the Terminal window to stop. The heater is switched off on exit.

The first start downloads Klipper (pinned to the commit `firmware.bin` was built from) into `klipper/` and sets up a Python environment in `klippy-env/`; both need internet and `git` + `python3` on the Mac. To rebuild the firmware, copy `firmware/klipper.config` to `klipper/.config` and run `make` there.

## Wiring

Board held with the five motor sockets along the top edge.

| What | Cable | Where on the board |
|---|---|---|
| 24 V power supply (8 A or more) | 2 wires | `DC IN` screw terminal, bottom-left corner. Follow the + / − printed on the board |
| Rapido X heater (24 V, 120 W) | black, 2 wires, either way round | `E0` screw terminal (third pair from the left, not `HB`) |
| Rapido X PT1000 sensor | white, 2 wires, either way round | `TH0`, right-most small socket on the bottom edge (not `THB`) |
| Heatsink fan, 24 V (not included with the hotend) | 2 wires, red = + | `FAN0` or `FAN1` |
| Apus 2 motor | 4-pin extension cable | `EM`, right-most motor socket on the top edge |
| Mac | Micro-USB data cable | Micro-USB socket, right edge |

Not used: `HB`, `THB`, endstops, the Apus 2 filament-sensor cable.

## Settings that matter (`config/printer.cfg`)

| Setting | Value | Source |
|---|---|---|
| Sensor | `PT1000`, 4.7 kΩ pull-up (calibrated by Step 1) | Phaetus Rapido X spec sheet |
| Max temperature | 350 °C (hotend rated 360 °C, silicone sock 320 °C) | Phaetus FAQ |
| Extruder steps | `rotation_distance: 1.0`, `gear_ratio: 10:58` | Phaetus Apus 2 instruction sheet |
| Motor current | 0.6 A, spreadCycle | Phaetus Apus 2 instruction sheet |
| Firmware build | STM32G0B1, 8 KiB bootloader, 8 MHz crystal, USB on PA11/PA12 | Klipper's config for this board |

## If something is off

The page explains Klipper's errors in plain words. The common ones:

- **Page says "No board found":** 24 V off, charge-only USB cable, or the board has not been flashed.
- **"Motor driver is not answering":** the 24 V supply is off. The bench retries by itself.
- **"ADC out of range":** sensor not in `TH0`, or a broken wire. Fix, then press Restart firmware.
- **Extruder turns the wrong way:** press "Reverse direction" in the Extruder card.

Logs are in `logs/`.
