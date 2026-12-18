# Line Aquarium

A minimal line-art aquarium for ESP32-S3 + ST7789 (240x320 landscape, 320x240).
Pure black background, 3 betta fish with soft 3D flowing tail fins, 2 slowly
tumbling jellyfish with fluffy tentacles, a few swaying plants, a sand strip
and sinking food flakes you can feed with a button or over serial.

## Hardware / Wiring

| Signal | ESP32-S3 GPIO |
|---|---|
| MOSI (SDA) | 11 |
| SCLK (SCL) | 12 |
| CS | 10 |
| DC | 9 |
| RST | 8 |
| BL | 13 |
| VCC | 3V3 |
| GND | GND |

Panel: ST7789 240x320, SPI mode 0. Feed button: BOOT button (GPIO0, active low).

## Build

Requirements: Arduino CLI with the `esp32:esp32` core (tested 4.0.0), plus
`Adafruit GFX Library` and `Adafruit ST7735 and ST7789 Library`.

```
arduino-cli compile -b "esp32:esp32:esp32s3:CDCOnBoot=cdc,FlashSize=16M,PSRAM=opi,PartitionScheme=huge_app" .
```

Flash the result at `0x10000` (bootloader at `0x0`, partitions at `0x8000`).

## Controls

- **BOOT button (GPIO0)**: drop a pinch of food.
- **Serial @115200**:
  - `FEED [x]` — drop food at x (or random x)
  - `MODE 0|1` — full-frame or dirty-rect rendering
  - `SPI <MHz>` — set SPI clock (20-80)
  - `SHOT` — dump the framebuffer (used by `tools/shot.py`)
  - `HELP`

## What it does

- **Betta tail**: 3D veil fan on a 20 sectors x 20 radial cut grid, rendered
  with a fast incremental triangle rasteriser. The tail lags the body through
  a 20-step cascaded follow chain (root responds quickly, tip trails slowly),
  swims with a travelling lateral wave, and rolls/twists in turns.
- **Fish behaviour**: three fish wander, keep personal space, chase sinking
  flakes and eat them.
- **Jellyfish**: drift pulse-by-pulse far slower than the fish, slowly rotate
  to any orientation (full 360, bell not always upright), reach for food but
  never beat the fish to it. They keep personal space from each other and the
  fish.
- **Rendering**: runs at roughly 25-32 fps with dirty-rect updates.

## Screenshot helper

```
python tools/shot.py COM3 out.png
```

Requires `pyserial`. Opens the serial port, sends `SHOT`, receives the
320x240 RGB565 framebuffer and writes a PNG.
