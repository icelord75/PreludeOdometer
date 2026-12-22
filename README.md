# PreludeOdometer

[![Build](https://github.com/icelord75/PreludeOdometer/actions/workflows/build.yml/badge.svg)](https://github.com/icelord75/PreludeOdometer/actions/workflows/build.yml)
[![PlatformIO](https://img.shields.io/badge/PlatformIO-atmelavr-orange)](https://platformio.org/)
[![License: LGPL v3](https://img.shields.io/badge/license-LGPL%20v3-blue)](LICENSE)

Dot matrix LED display replacement for the mechanical odometer of the **Honda Prelude IV**.

Two 8-character Avago HCMS-297x displays are built into the instrument cluster:
the one in the tachometer shows the total mileage, the one in the speedometer shows
trip A, trip B, motor hours, outside temperature or fuel consumption.
The controller also drives the needle LEDs and the electroluminescent (Indiglo)
cluster illumination with separate day/night levels.

[![Instrument cluster with LED odometer](docs/images/cluster.jpg)](https://www.youtube.com/watch?v=CyNxM1pS85o)

▶️ **[Watch the video](https://www.youtube.com/watch?v=CyNxM1pS85o)**

| Start-up logo | Trip A | Setup menu |
|:---:|:---:|:---:|
| ![Logo](docs/images/logo.jpg) | ![Trip A](docs/images/trip.jpg) | ![Setup](docs/images/setup.jpg) |

<sub>Photos are taken from the video, recorded with an earlier firmware version (setup item names differ slightly).</sub>

## Features

- Arduino Nano (ATmega328P) controller
- Total mileage, 8 digits, optional leading zeros
- A/B trip, up to 9999.9 km
- Motor hours counter with configurable service limit and blinking `MOTORLMT` warning
- Outside temperature (DS18S20 / DS18B20 / DS1822)
- Fuel consumption from the injector signal: instant (l/100 km, l/h when standing) and long-term average
- Configurable tire size and VSS pulses per wheel revolution
- Configurable needle, display and Indiglo brightness for day and night
- Power-loss safe storage in FRAM (two copies with CRC)

## Display

```
   tachometer       speedometer
  ┌──────────┐   ┌─┬───────────┐
  │    123456│   │A│   1234.5  │   A / B – trip, km
  │    123456│   │M│    150.5  │   M     – motor hours
  │    123456│   │T│  -12.3°C  │   T     – outside temperature
  │    123456│   │I│     8.7   │   I     – instant l/100 km (l/h below 5 km/h)
  │    123456│   │F│     9.4   │   F     – average l/100 km since reset
  └──────────┘   └─┴───────────┘
   total, km      mode  value
```

`FRAM ERR` in the total field means the FRAM chip does not answer; distance is still
counted in RAM and added once the FRAM is back.

## Controls

| Button | Mode | Short press | Long press (1 s) |
|--------|------|-------------|------------------|
| **Button** | Trip | Next value: A → B → M → T → I → F | Reset the shown A / B / M / F counter |
| **Setup** | Trip | – | Enter setup |
| **Button** | Setup | Increase current value | Next setup item (repeats while held) |
| **Setup** | Setup | Next setup item | Save and exit setup |

## Setup menu

| # | Item | Range | Default |
|---|------|-------|---------|
| 0 | `Tires` width | 165 … 305 mm | 205 |
| 1 | `Tires` aspect ratio | 25 … 85 % | 55 |
| 2 | `Tires` rim | R13 … R22 | R15 |
| 3 | `NeedlDay` needle, day | 1 … 255, step 16 | 255 |
| 4 | `NeedlNht` needle, night | 1 … 255, step 16 | 127 |
| 5 | `DsplyDay` display, day | 1 … 15 | 15 |
| 6 | `DsplyNht` display, night | 1 … 15 | 10 |
| 7 | `IndglDay` Indiglo, day | 1 … 255, step 16 | 255 |
| 8 | `IndglNht` Indiglo, night | 1 … 255, step 16 | 127 |
| 9 | `NrmalRPM` nominal RPM (1 h at this RPM = 1 motor hour) | 1000 … 6000, step 200 | 2000 |
| 10 | `HoursLmt` motor hours limit | 10 … 1000 h, step 10 | 200 |
| 11 | `LeadZero` leading zeros | On / Off | Off |
| 12 | `VSS PPR` VSS pulses per wheel revolution | 1 … 32 | 4 |
| 13 | `InjFlow` injector flow | 100 … 1000 cc/min, step 5 | 345 |
| 14 | `InjDead` injector dead time | 0 … 2000 µs, step 50 | 1000 |

The item name is shown on the tachometer display, the value on the speedometer display.
Brightness items are previewed live while they are being adjusted.

### Calibration

Wheel circumference is calculated from the tire size:
`π × (rim × 25.4 + 2 × width × aspect / 100)`.
Compare the trip with GPS over 10–20 km and adjust *VSS pulses per wheel revolution*
(or the tire size) if needed.

### Fuel consumption

Fuel is calculated from the open time of one injector (cylinder 1):
`(pulse width − dead time) × flow × 4 injectors`, assuming sequential injection.
`I` is averaged over 1 s, `F` over the distance since its last reset (shown after 100 m).

> **Not verified in the car yet.** Stock H22A injector flow is quoted as 310 or
> 345 cc/min depending on the source, and the dead time is a typical value.
> Calibrate on a full tank: compare `F` with the litres at the pump and scale
> `InjFlow` by `pump / displayed`.

Injector input (A1) is active LOW: the injector wire is at +12 V when closed and is
pulled to ground by the ECU while open. It needs one extra wire from ECU pin A1 and a
small divider with a clamp (10 kΩ at the tap, 6.8 kΩ and a 5.1 V zener to GND).
See **[docs/fuel-wiring.md](docs/fuel-wiring.md)** for the circuit, routing through the
boards, checks and calibration.

## Hardware

### Pinout

| Nano pin | Signal | Direction |
|----------|--------|-----------|
| D2 | VSS (vehicle speed sensor) | in |
| D3 | RPM | in |
| D4 | LED DAT | out |
| D5 | LED Reg | out |
| D6 | LED Clk | out |
| D7 | LED En | out |
| D8 | LED RST | out |
| D9 | Needle illumination (PWM) | out |
| D10 | Indiglo illumination (PWM) | out |
| D11 | Setup button | in |
| D12 | Mode button | in |
| D13 | OneWire DS18x20 | in/out |
| A0 | Dimming (HIGH = night) | in |
| A1 | Injector #1 signal (via divider, active LOW) | in |
| A4 / A5 | FRAM SDA / SCL (FM24Cxx, 0x50) | I²C |
| +5V / GND | LM2596HV regulator | power |

Schematics (Eagle) and the connector wiring table are in [`schematics/`](schematics).

## Build & upload

Requires [PlatformIO](https://platformio.org/).

```bash
pio run                 # build
pio run -t upload       # flash the Nano
pio device monitor      # serial log, 115200 baud
```

Uncomment `#define DEBUG` in `src/odometer.cpp` for verbose serial output.

## Storage

Counters are stored in FRAM as integers (meters, motor seconds), settings as a separate
record. Each record is written alternately into two slots with a sequence number and
CRC‑8, so a power loss during a write always leaves the previous valid copy.

| Address | Content |
|---------|---------|
| 0 … 37, 200 … 201 | Old firmware data (read once for migration, never written) |
| 64 / 96 | Counters, slot 0 / 1 |
| 128 / 160 | Settings, slot 0 / 1 |
| 208 / 224 | Average fuel consumption (fuel, distance), slot 0 / 1 |

On the first start the values of the old firmware (float km / hours) are migrated
automatically.

## License

**PreludeOdometer** is available under the GNU LGPL v3 license, see [LICENSE](LICENSE).
