[README (2).md](https://github.com/user-attachments/files/31511078/README.2.md)
# Pocket Ryan - Voice Trainer

A real-time voice training tool built on the ESP32-S3, designed for vocal feminization practice. Runs on a 2.8" touchscreen with live pitch detection, formant tracking, spectrogram visualization, and coaching feedback — no phone or computer required during practice.

## What It Does

Ryan listens to your voice through an INMP441 MEMS microphone and shows you:

- **Pitch** — your fundamental frequency in Hz, musical note, and cents offset
- **Spectrogram** — a scrolling waterfall of your vocal harmonics with F0/F1/F2 overlay
- **Vowel space** — a 2D plot of your formant positions (F1 vs F2) with labeled vowel targets
- **Voice quality** — jitter, shimmer, spectral tilt, harmonics-to-noise ratio, resonance
- **Register** — chest, mix, head, falsetto, or whistle detection
- **Vibrato** — rate and depth when detected
- **Coaching** — one prioritized instruction at a time ("steady pitch", "brighten resonance", etc.)
- **Warmup exercises** — timed siren glides with coverage scoring and a piezo reference tone

All processing happens on-device in real time. No cloud, no app, no latency.

## Hardware

### Required

| Part | Description |
|------|-------------|
| **Panlee ZX2D80CE02S-2432** | ESP32-S3 board with 2.8" IPS touchscreen (240×320, ILI9341, FT6336G touch) |
| **INMP441** | I2S MEMS microphone breakout |
| **AMS1117-3.3** | 3.3V voltage regulator (the board header only has 5V) |
https://www.amazon.com/dp/B089MZM12H?ref=ppx_yo2ov_dt_b_fed_asin_title&th=1
https://www.amazon.com/dp/B0F944JC5N?ref=ppx_yo2ov_dt_b_fed_asin_title&th=1
https://www.amazon.com/dp/B0GGBCMWCQ?ref=ppx_yo2ov_dt_b_fed_asin_title&th=1

### Optional

| Part | Description |
|------|-------------|
| **Passive piezo buzzer** | For reference tones during warmup exercises |

### Wiring

**AMS1117 regulator** (provides 3.3V for the mic from the board's 5V header):

| AMS1117 | Board |
|---------|-------|
| IN | 5V |
| GND | GND |
| OUT | → mic VDD |

> **Before connecting the mic:** power the board with only the regulator wired and measure OUT to GND. You want 3.2–3.4V. If it reads 5V or 0V, stop and check wiring.

**INMP441 microphone:**

| INMP441 | Connect to |
|---------|------------|
| VDD | Regulator OUT (3.3V) |
| GND | Board GND |
| L/R | **GND** (must not float — selects left channel) |
| SCK | GPIO 10 |
| WS | GPIO 11 |
| SD | GPIO 12 |

**Piezo buzzer** (optional):

| Piezo | Board |
|-------|-------|
| Either leg | GPIO 13 |
| Other leg | GND |

Passive piezo, polarity doesn't matter.

### Pin Map

| GPIO | Function |
|------|----------|
| 10 | I2S SCK (mic clock) |
| 11 | I2S WS (mic word select) |
| 12 | I2S SD (mic data) |
| 13 | Piezo buzzer (LEDC PWM) |
| 14, 21 | Free |

> The LCD uses I2S_NUM_0 via an 8080 parallel bus. The mic uses I2S_NUM_1. Both I2S peripherals are occupied, so an I2S audio amplifier is not possible without giving one up.

## Software Setup

### Prerequisites

- **ESP-IDF v5.1.4** — tested and working. v5.3+ has display driver incompatibilities with this BSP.
- **QMSD-ESP32-BSP** — the vendor's board support package: [github.com/smartpanle/QMSD-ESP32-BSP](https://github.com/smartpanle/QMSD-ESP32-BSP)

### BSP Configuration

Two changes to the BSP are required after cloning:

**1. I2C timeout** — reduce from 100ms to 10ms. The touch controller (FT6336G) occasionally blocks, and 100ms stalls the GUI task:

```
# In components-third-party/i2c_bus/i2c_hal/i2c_device_hal.h
# and components-third-party/i2c_bus/i2c_hal_master/i2c_device_hal.h

#define I2C_TIMEOUT_MS (10)    // was (100)
```

**2. LVGL theme transitions** — disable to prevent style-transition allocations that stall on button press:

```
# In components-third-party/ui_engine/lvgl8/lvgl/lv_conf.h

#define LV_THEME_DEFAULT_TRANSITION_TIME 0    // was 80
#define LV_THEME_DEFAULT_GROW 0               // was 1
```

### Build

```bash
# Clone the BSP (if not already done)
git clone https://github.com/smartpanle/QMSD-ESP32-BSP.git

# Apply the BSP patches above

# Navigate to the example project
cd QMSD-ESP32-BSP/example/get-start

# Copy the Ryan source
cp path/to/ryan.c main/main.c

# Build and flash
idf.py -p /dev/cu.usbmodem1101 build flash monitor
```

Replace the port with your actual serial port (`ls /dev/cu.*` on Mac, `COM4` etc. on Windows).

A full clean build takes several minutes. After the first build, incremental builds are faster, but **if you see crashes on boot after changing `main.c`, do `rm -rf build` and rebuild from scratch** — incremental builds occasionally produce corrupted binaries with this BSP.

### Demo Mode

The source includes a demo mode for testing without the microphone:

```c
static int demo_mode = 1;   // 1 = simulated audio, 0 = live mic
```

Set to `0` once the mic is wired and verified.

## Tabs

### T — Train
The main practice view. Shows pitch (Hz and note), register, cents offset, confidence/level/clarity bars, a pitch trail with target band shading, position and stability bars, hold timer, jitter, shimmer, spectral tilt, onset detection, resonance, HNR, vibrato, and a coaching cue line.

### S — Spec
A 270px-tall scrolling spectrogram (0–8 kHz) with detected F0 as a white trace and F1/F2/F3 markers. Formant values displayed below.

### V — Vowel
A square F1×F2 vowel space plot with labeled reference vowels (EE, EH, AH, OH, OO) and a live cursor tracking your formants. A target resonance box outlines the F2 1700–2400 × F1 400–700 zone.

### W — Warm
Siren glide warmup exercise. Configurable duration (8s / 15s / 30s). Shows a progress bar with a midpoint marker for the turn-around, a countdown timer, and a coverage score. The piezo plays the bottom of your range as a reference tone at the start.

### = — Set
Target range presets (85–120, 145–175, 180–220, 220–300 Hz), auto-range toggle, theme switch (DARK / LIGHT), calibration, session stats (avg, in-target %, best hold), a 60-second pitch history sparkline, CSV export, and session reset.

## Themes

- **DARK** — black background, trans-flag magenta (#F5A9C8) and pale teal (#5BE7E7) accents
- **LIGHT** — off-white background with the same hues darkened for contrast

## Technical Details

### DSP Pipeline

- **Pitch detection**: YIN algorithm, 512-sample frames at 16 kHz, threshold 0.10
- **Formant tracking**: FFT peak detection with 3-pass 7-bin triangular smoothing (merges harmonics into the formant envelope), 200 Hz minimum peak separation, parabolic interpolation for sub-bin accuracy
- **Spectrogram**: 512-point FFT, Hann window, 0–8 kHz range, gamma 0.35 for real-speech gain
- **Jitter**: cycle-to-cycle pitch deviation over an 8-frame window
- **Shimmer**: cycle-to-cycle amplitude deviation
- **Spectral tilt**: high-band vs low-band FFT energy ratio in dB
- **HNR**: harmonic-to-noise ratio from YIN's harmonicity estimate
- **Vibrato**: autocorrelation of the pitch history buffer, 3.5–8 Hz range
- **Register**: heuristic from pitch, spectral tilt, and harmonicity

### Memory

- LVGL runs on the system heap (`LV_MEM_CUSTOM 1`) with ~260 KB of internal DRAM available
- The spectrogram framebuffer (240 × 270 × 2 bytes = 129 KB) is allocated from PSRAM
- The board has 2 MB of PSRAM and 8 MB of flash

### Known Constraints

- **No Bluetooth audio**: the ESP32-S3 has BLE only (no Classic BT/A2DP), so it cannot stream to Bluetooth speakers
- **Both I2S peripherals are used**: I2S0 for the LCD's 8080 parallel bus, I2S1 for the microphone. An I2S DAC/amplifier would require giving up one
- **5 tabs maximum**: 6 tabs occasionally causes boot crashes due to LVGL memory pressure during the initial layout pass
- **Button pressed-state styles must be removed**: LVGL's default theme allocates a style-transition buffer on every button press via `lv_obj_set_state()`. On this hardware, that allocation stalls. Every button calls `lv_obj_remove_style(btn, NULL, LV_STATE_PRESSED)` after creation to take the early `_LV_STYLE_STATE_CMP_SAME` return instead

## CSV Export

Tap CSV on the Set tab to output session data over the serial monitor:

```
--- RYAN SESSION CSV ---
metric,value
avg_hz,205
min_hz,180
max_hz,230
target_lo,180
target_hi,220
in_target_pct,72
best_hold_s,3.2
sec,hz
0,192
1,200
2,208
...
--- END CSV ---
```

## License

MIT

## Credits

Built with [QMSD-ESP32-BSP](https://github.com/smartpanle/QMSD-ESP32-BSP), [LVGL 8](https://lvgl.io/), and [ESP-IDF](https://github.com/espressif/esp-idf).
