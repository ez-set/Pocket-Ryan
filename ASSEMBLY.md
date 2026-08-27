# Ryan Voice Trainer — Assembly & First Boot

## What You Need

- Panlee ZX2D80CE02S-2432 board
- INMP441 I2S MEMS microphone breakout
- AMS1117-3.3V voltage regulator module
- Passive piezo buzzer (optional, for reference tones)
- Hookup wire (5–6 connections)
- Soldering iron (the AMS1117 module may arrive without pins)
- Multimeter
- USB-C cable (data-capable, not charge-only)

## Step 1: Prepare the Regulator

The board's external header provides 5V but not 3.3V. The INMP441 needs 3.3V, so the AMS1117 regulator steps it down.

If your AMS1117 module arrived as a "soldering kit," solder the header pins first.

Wire the regulator to the board's header:

```
Board 5V  ──→  AMS1117 IN
Board GND ──→  AMS1117 GND
```

**Do not connect anything to OUT yet.**

## Step 2: Verify 3.3V

Plug the board into USB. With a multimeter, measure **AMS1117 OUT to GND**.

- **3.2–3.4V** → good, proceed
- **5V** → IN and OUT are swapped, fix the wiring
- **0V** → bad solder joint or dead regulator

Unplug the board before proceeding.

## Step 3: Wire the Microphone

With the board **unplugged**:

```
AMS1117 OUT ──→  INMP441 VDD
Board GND   ──→  INMP441 GND
Board GND   ──→  INMP441 L/R    ← CRITICAL: must be tied to GND
Board IO10  ──→  INMP441 SCK
Board IO11  ──→  INMP441 WS
Board IO12  ──→  INMP441 SD
```

**The L/R pin selects the I2S channel.** If it floats (not connected), the mic outputs nothing and `rms` stays at 0. Tie it to GND for left channel.

## Step 4: Wire the Piezo (Optional)

```
Board IO13  ──→  Piezo (either leg)
Board GND   ──→  Piezo (other leg)
```

Passive piezo, polarity doesn't matter. This provides reference tones during warmup exercises.

## Step 5: Flash the Firmware

### Install ESP-IDF v5.1.4

Follow the [ESP-IDF installation guide](https://docs.espressif.com/projects/esp-idf/en/v5.1.4/esp32s3/get-started/index.html) for your OS. Use **v5.1.4** specifically — later versions have driver incompatibilities with this board's BSP.

### Clone the BSP

```bash
git clone https://github.com/smartpanle/QMSD-ESP32-BSP.git
cd QMSD-ESP32-BSP
```

### Apply Required Patches

**I2C timeout** (prevents touch-induced GUI stalls):

Edit both files:
- `components-third-party/i2c_bus/i2c_hal/i2c_device_hal.h`
- `components-third-party/i2c_bus/i2c_hal_master/i2c_device_hal.h`

Change:
```c
#define I2C_TIMEOUT_MS (100)
```
To:
```c
#define I2C_TIMEOUT_MS (10)
```

**LVGL theme transitions** (prevents button-press stalls):

Edit `components-third-party/ui_engine/lvgl8/lvgl/lv_conf.h`:

```c
#define LV_THEME_DEFAULT_TRANSITION_TIME 0    // was 80
#define LV_THEME_DEFAULT_GROW 0               // was 1
```

### Build and Flash

```bash
cd example/get-start
cp path/to/ryan.c main/main.c
idf.py -p PORT build flash monitor
```

Replace `PORT` with your serial port:
- Mac: `ls /dev/cu.*` → typically `/dev/cu.usbmodem1101`
- Windows: typically `COM4`
- Linux: typically `/dev/ttyUSB0` or `/dev/ttyACM0`

First build takes several minutes. Watch for `Ryan Voice Trainer starting` in the log.

## Step 6: Verify the Mic

In the serial monitor, you should see:

```
I (xxx) RYAN: INMP441 ready
I (xxx) RYAN: audio task alive
I (xxx) RYAN: pitch=0 rms=5 f1=0 f2=0
```

Speak into the mic. You should see:

```
I (xxx) RYAN: pitch=205 rms=150 f1=580 f2=1400
```

### Troubleshooting

| Symptom | Cause | Fix |
|---------|-------|-----|
| `pitch=0` always, `rms=0` | L/R pin floating | Wire L/R to GND |
| `pitch=0` always, `rms` moves | Gate too high or mic too far | Speak louder or move closer |
| `i2s_driver_install failed` | Wrong I2S port or pin conflict | Check wiring matches GPIO 10/11/12 |
| Display blank after flashing | Stale build artifacts | `rm -rf build` and rebuild |
| Crash on boot (`Guru Meditation`) | LVGL memory | `rm -rf build` and rebuild; if persistent, run `idf.py erase-flash` first |
| Buttons freeze the display | Theme transitions not disabled | Apply the `lv_conf.h` patch |
| Stuck on wrong theme (white bg) | Theme saved in NVS | `idf.py erase-flash` then reflash |

## Step 7: Use It

- **Swipe** left/right to switch tabs
- **Tab T** (Train) — the main practice view; sing and watch your pitch, resonance, and coaching cues
- **Tab S** (Spec) — spectrogram; watch your harmonics
- **Tab V** (Vowel) — vowel space; practice EE/AH/OO and watch the cursor move
- **Tab W** (Warm) — siren glide warmup; tap the duration button to set 8/15/30 seconds, then START
- **Tab =** (Set) — presets, calibration, theme, stats, CSV export

### Tips

- Hold the mic 2–4 inches from your mouth for best results
- Sustained vowels ("ahhh" for 3+ seconds) give the most stable readings
- The coaching cue on the Train tab tells you the most important thing to fix
- Use CAL on the Set tab to auto-detect your comfortable range
- The spectrogram's white trace is your detected pitch — it should ride the lowest harmonic band
- CSV export sends data over the serial connection; capture it with a terminal logger
