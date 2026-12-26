# Cursed Santa — ESP32 Motion-Triggered Audio Tracker

![ESP-IDF](https://img.shields.io/badge/ESP--IDF-v6.1-E7352C)
![Platform](https://img.shields.io/badge/platform-ESP32-blue)
![Language](https://img.shields.io/badge/language-C-blue)

**Shake Cursed Santa, press his button, or pull his power pack — he
answers with a sound clip, thrashing motors, glowing red eyes, and a
full 360° head spin.**

Cursed Santa is an interaction-only ESP32 toy: a Santa figure (dogs
he's holding included) rebuilt around a classic ESP32-WROVER CAM
(Freenove FNK0060 in its matching **classic** GPIO Extension Board).
An MPU-6xxx accelerometer watches for throws and hard shakes, a sensed
external battery pack watches for removal, and Santa's own button
covers normal play. Each event plays an MP3 clip from a microSD card
through the ESP32's internal DAC and a PAM8403 amplifier, while
driving Santa's and the dogs' DC motors, the red-eye LEDs, and a
28BYJ-48 stepper that spins Santa's head exactly one revolution.
Nothing plays at boot and nothing runs on a schedule — every sound
and movement is triggered by somebody touching the toy.

> Despite the board's name, the OV2640 camera is **not used** — there
> is no camera or computer-vision firmware here. Its former camera
> GPIOs are simply free general-purpose pins, reused for the motors
> and LEDs. "Tracker" refers to tracking motion, power, and button
> events, not tracking objects with a camera.

## How it behaves

What runs during each clip is one table in `firmware/main/clips.c`
(`SHOW_MERRY` / `SHOW_UPSET` / `SHOW_FERAL`) — remap motors, LEDs, and
head spins there and recompile; no rewiring needed.

| Trigger | Clip folder | What happens |
|---|---|---|
| Toy-button press (GPIO32), or console `p` | `merry/` | A merry clip from a shuffle-bag deck: Santa and the dogs bob along (both motors), red-eye LEDs off, head stays facing front |
| Shake or throw detected by the IMU | `upset/` | An upset clip (its own shuffle-bag deck): Santa and the dogs thrash (both motors), red-eye LEDs on, stepper makes 1 rev CCW (one 360° head spin, lands facing front) |
| External power pack unplugged / switched off | `feral/` | A feral clip (its own shuffle-bag deck) with the same "hostile" preset: both motors, LEDs, 1 rev — the scare differs by trigger (thrown vs unplugged), not by outputs |
| Console `r` while a clip plays | — | Stops the clip immediately (outputs off) |

Detection details, all tunable in the modules named:

- **Throw/shake** (`imu.c` + `throw_detect.c`, sampled at 50 Hz):
  fires on a hard shake (deviation from the tracked gravity baseline
  over 2 g sustained briefly) or on the classic throw arc — near
  weightlessness (< 0.4 g) followed by impact (> 1.6 g deviation).
  Slow reorientation and gentle handling don't fire, and a 3 s
  cooldown prevents retriggering.
- **Power removal** (`pow_sense.c` + `pow_detect.c`): the separate
  battery pack is sensed through a 10 kΩ/1 kΩ divider into an ADC
  pin. Presence arms at ≥ 2.5 V; a sustained drop to ≤ 2.0 V for 1 s
  counts as removal, so brief dips and switch bounce are ignored.
- **Clips** (`clips.c`): up to 32 MP3s are scanned from the three
  folders above. Each category rotates through a shuffled deck, so
  clips cycle without running in the same order — or back-to-back —
  every time. If no card or no clips are present, clip playback is
  disabled but the detector, tones, and console keep working.

## Hardware

| Part | Notes |
|---|---|
| Freenove ESP32-WROVER CAM (FNK0060, classic ESP32) + **classic** GPIO Extension Board | The ESP32-S3 extension board has a different pinout and does not fit — do not substitute it |
| MPU-6050 / MPU-6500 / MPU-9250 accelerometer module (GY-521) | I2C, accel-only use; bench unit is an MPU-6500 |
| ES7148 + PAM8403 audio module and speaker | Used via its analog L input (see wiring note) |
| 28BYJ-48 stepper + ULN2003 driver board | One counted revolution per burst |
| 2× small DC motors (ex-toy) via NPN transistors | With flyback diodes across each motor |
| 2× LEDs ("red eyes") via 220 Ω resistors | Driven together as one output |
| Momentary push button | The toy's own button, contact to GND |
| External battery pack (separate from the ESP32 supply) | Sensed by divider; unplugging it is the "feral" trigger |
| microSD card | Holds only the MP3 folders; firmware itself flashes over USB |

### Pin map

The single source of truth is `firmware/main/board_pins.h`.

| Function | ESP32 pin | Wiring |
|---|---|---|
| Analog audio out | GPIO25 (DAC1_CH0) | To the audio module's analog L input → PAM8403 amp → speaker (mono; stereo clips are downmixed) |
| IMU I2C | SDA GPIO21, SCL GPIO22 | MPU-6xxx at 0x68 (0x69 with AD0 high) |
| Stepper IN1–IN4 | GPIO13 / 4 / 5 / 18 | ULN2003 inputs |
| Toy motor 1 | GPIO23 | 1 kΩ → NPN base; motor+ to 5 V, flyback diode across motor |
| Toy motor 2 | GPIO19 | Same topology as motor 1 |
| Toy button | GPIO32 | Internal pull-up; button contact to GND (press = low) |
| LEDs | GPIO26 / GPIO27 | Each via 220 Ω to its LED anode |
| Power-pack sense | GPIO33 (ADC1_CH5) | 10 kΩ/1 kΩ divider from pack+; common GND |
| Decoy-pack sense | GPIO34 (ADC1_CH6) | 10 kΩ/1 kΩ divider from the toy batteries; presence is logged/shown, it does not trigger a clip |
| microSD (1-bit SDMMC) | CLK GPIO14, CMD GPIO15, DATA GPIO2 | Onboard slot on v3.0 boards; bare socket wired to these pins on v1.6 boards |
| Console | UART0 GPIO1/3 | CH340 USB-serial (Micro-USB on v1.6, USB-C on v3.0) |

**Board-specific caution:** the extension board's EXT-3.3V tab pin
must stay out of the + rail (insulate it or leave it unplugged) —
both + rails are 5 V in this build, powered from a USB 5 V/2 A
supply, and 3.3 V into a 5 V rail would short the supply.

**Audio note:** the bench module's ES7148 I2S section is dead (its
25 MHz crystal isn't running), which is why playback uses the ESP32's
internal DAC into the module's analog input rather than I2S.

## Audio clips (microSD)

No audio is included in this repository — supply your own MP3s.
Prepare a FAT32 microSD card with this layout at its root:

```
merry/    <- played on toy-button press
upset/    <- played on shake/throw
feral/    <- played when the external pack is removed
```

Copy your `.mp3` files into those folders (44.1 kHz MP3s are a good
default; the firmware decodes with the `esp_audio_codec` MP3 decoder
and reconfigures the DAC to each clip's sample rate). A whole clip is
buffered in RAM while it plays, and at most 32 clips across all three
folders are picked up. The card holds only these folders — the
firmware is flashed to the ESP32 itself over USB, never to the card.
If the card is missing or empty, the firmware logs how to prepare one
and carries on without clip playback.

## Build & flash

Requires [ESP-IDF](https://github.com/espressif/esp-idf) **v6.1**.
The project is configured for the board's 4 MB flash (custom
partition table, `firmware/partitions.csv`), quad PSRAM, and the
`espressif/esp_audio_codec` component (≥ 2.0.0, pinned in
`firmware/dependencies.lock`), which the ESP-IDF component manager
downloads on the first build — that first build needs network access.

```bash
# once per shell, with ESP-IDF installed (adjust the path as needed):
. ~/esp/esp-idf/export.sh

cd firmware
idf.py set-target esp32
idf.py -p /dev/ttyUSB0 flash monitor
```

Replace `/dev/ttyUSB0` with your board's serial port (e.g. a `COMx`
port on Windows). If flashing stalls at "Connecting…", hold the BOOT
button, tap RST, then release BOOT.

On boot you'll see a brief both-LED flash, then log lines confirming
the audio path, any clips found on the card, the IMU, and pack
present/absent. Nothing plays automatically — press the toy button
(or `p`/`r`) for a merry clip, give the rig a shake for upset, or
unplug the pack for feral.

### Serial console controls

The USB monitor doubles as a bench-test console:

| Key | Action |
|---|---|
| `p` | Simulate a toy-button press (plays a merry clip) |
| `r` | Toggle a merry clip (start / stop) |
| `t` | Stepper: one revolution CCW |
| `m` / `n` | Toggle toy motor 1 / motor 2 |
| `1` / `2` | Toggle LED 1 / LED 2 |
| `z` / `x` | Toy-motor speed down / up (10% steps) |
| `+` / `-` | Volume up / down (10% steps) |
| `a` | 880 Hz test tone for 3 s (proves the amp/speaker path) |
| `v` | Print sensed pack voltage and presence |
| `o` | Print output/LED/motor/button state |
| `s` | Narrated full wiring self-test (each output in turn, logged so you can match log lines to parts) |

## Project layout

Only the C firmware and its host-side C tests live in this
repository; the wiring table above and `board_pins.h` are the pin
reference.

| Path | What |
|---|---|
| `firmware/main/main.c` | Boot, LED boot flash, serial console (see table above) |
| `firmware/main/clips.c` | SD-card MP3 player, per-category shuffle-bag decks, trigger priority queue, and the `SHOW_*` output table |
| `firmware/main/audio.c` | DAC output shared by the tone generator and the clip player (mono downmix, volume) |
| `firmware/main/imu.c` + `throw_detect.c` | MPU-6xxx I2C driver (probe, bus-reset recovery) and the pure-logic throw/shake detector |
| `firmware/main/pow_sense.c` + `pow_detect.c` | ADC pack sensing (pack + decoy pack) and the debounced present/absent detector with hysteresis |
| `firmware/main/motor.c` | 28BYJ-48 stepper via ULN2003; non-blocking counted-revolution bursts |
| `firmware/main/secondary_outputs.c` | Toy motors (PWM via LEDC), LEDs, button with debounce, wiring self-test |
| `firmware/main/board_pins.h` | The one pin map for this build |
| `tests/test_throw_detect.c`, `tests/test_pow_detect.c` | Host unit tests for the two pure-logic detectors |

## Tests

The throw and power detectors are hardware-free logic, so they build
and run on any host with a C compiler — no ESP-IDF needed:

```bash
cc -Wall -Wextra -I firmware/main firmware/main/throw_detect.c tests/test_throw_detect.c -o test_throw_detect -lm && ./test_throw_detect
cc -Wall -Wextra -I firmware/main firmware/main/pow_detect.c tests/test_pow_detect.c -o test_pow_detect -lm && ./test_pow_detect
```

Both suites print `PASS`/`FAIL` per case and exit non-zero on any
failure (throw detection: resting, slow reorientation, gentle shake,
single-sample glitches, free-fall-plus-impact, cooldown/re-arm;
power detection: arming, brief dips, sustained removal, hysteresis).

## Customising

- **What moves/lights per clip:** edit the `SHOW_MERRY`,
  `SHOW_UPSET`, and `SHOW_FERAL` rows at the top of
  `firmware/main/clips.c`.
- **Pins:** edit `firmware/main/board_pins.h` (and the matching
  wiring).
- **Throw sensitivity:** thresholds and timings in `imu.c`
  (`throw_config_t` values passed to `throw_init`).
- **Pack thresholds:** voltages/timings in `pow_sense.c`
  (`pow_config_t`); change `DIVIDER_RATIO` there if your sense
  divider resistors differ.
