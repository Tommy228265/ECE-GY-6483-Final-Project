# SynapSense — wrist-worn convulsive seizure detection (Embedded Challenge Fall 2026)

Educational prototype, **not a medical device**. Target: generalized and focal-to-bilateral
tonic–clonic seizures (clonic phase), detected from wrist motion on a **Seeed XIAO nRF52840 Sense**
and reported to a phone over Bluetooth LE.

| Rubric item | Where |
|---|---|
| 1. Physical embodiment (case for controller + battery, 22 mm strap) | `enclosure/` — `case_body.stl`, `board_tray.stl`, `lid.stl`, generator `make_enclosure.py`, previews |
| 2. One-page PDF for the user | `docs/SynapSense_OnePage.pdf` (source `docs/onepage.html`) |
| 3. PlatformIO project, XIAO nRF52840 Sense **mbed** board | `platformio.ini` (`board = seeed-xiao-mbed-nrf52840-sense`, Arduino framework on Mbed OS) |
| 4. IMU acquisition + real-time data window on the controller | `src/imu.*` (register-level LSM6DS3TR-C driver, FIFO + watermark IRQ), `src/sample_ring.h` (19.7 s ring buffer), sensor thread in `src/main.cpp` |
| 5. Classifier / signal processing | `lib/SeizureDetector/` (`features.*`, `detector.*`, `fall.*`, `fft.*`), unit tests in `test/test_detector/` |
| 6. BLE notifications to a phone (nRF Connect) | `src/ble_link.*` (SynapSense service: event text, live status, commands, binary record; Nordic UART Service; Battery Service); optional spoken-alert web page `phone/index.html` (https://tommy228265.github.io/synapsense-alerts/, Bluefy on iPhone) |
| 7. Efficient use of the hardware | see "Embedded design" below |

## Build, flash, test

```bash
pio run -e xiao                 # build
pio run -e xiao -t upload       # flash over USB-C (double-tap reset if the upload port is not found)
pio device monitor -e xiao      # serial console, 115200 baud (type ? for commands)
pio test -e native              # 15 detector + fall unit tests on the computer
```

Tools (computer side, optional): `pip install -r tools/requirements.txt`
* `python tools/ble_monitor.py` — connects like a phone, prints notifications, sends typed commands
  (`--send T wait:31 C --seconds 30` runs a scripted demo + cancel).
* `python enclosure/make_enclosure.py` — regenerates the STL files (all dimensions are parameters at the top).

## Phone (nRF Connect, no custom app)

1. Scan → connect to **SynapSense**. The **SynapSense service 7B3A0001** is listed first:
   * **Event `7B3A0002`** (notify, UTF-8): one short line per event, e.g. `PRE-ALERT 5.6Hz, C=cancel`,
     `SEIZURE ALERT! 5.2Hz 99%`, `SEIZURE ENDED, lasted 51s`, `POSSIBLE FALL, 2.3g`, `LOW BATTERY, CHARGE`.
   * **Status `7B3A0003`** (notify, UTF-8): live line updated every second, e.g. `IDLE 11mg 0.0Hz 91%`
     (state, dynamic acceleration, dominant frequency, battery).
   * **Command `7B3A0004`** (write, UTF-8): `C` cancel/acknowledge, `S` status, `E` events, `T` demo
     seizure, `L10` personal calibration (10 min), `Y1..Y3` sensitivity, `W15` cancel window, `?` help.
   * Record `7B3A0005`: 20-byte binary record (type, state, event id, uptime, onset, duration, confidence,
     frequency×10, acc RMS mg, battery %, flags) for software.
2. Tap the **subscribe** button (↓ with a line) on Event and Status and choose UTF-8.
3. **Nordic UART Service** (TX `6E400003` notify / RX `6E400002` write) carries the detailed messages,
   e.g. the full alert line and the "what to do" instructions, and also accepts the commands.
4. **Battery Service 0x180F**.

## Detection pipeline

1. **Acquisition** — LSM6DS3TR-C at 52 Hz, accelerometer ±8 g, gyroscope ±2000 °/s (low-power/normal
   modes). Samples are batched in the IMU's FIFO; INT1 (FIFO watermark, 52 samples) wakes the sensor
   thread once per second. Gyro is powered only while the wrist moves (off after 20 s of stillness).
2. **Window** — every 1 s, the last 256 samples (4.9 s) are taken from the ring buffer.
3. **Features** — per-axis mean removal (gravity/orientation/gyro bias), dynamic acceleration RMS,
   peak-to-peak, peak |a|, jerk, gyro RMS, dominant frequency (Hann-windowed FFT, parabolic peak),
   power ratio in the clonic band 1.8–9 Hz, periodicity (normalized autocorrelation, 1.5–10 Hz),
   tremor ratio 8–20 Hz, clipping fraction, activity class (still / light / walk-run / vigorous).
4. **Candidate stage** — score 0–100 (energy 35 %, frequency 20 %, periodicity 20 %, rotation 15 %,
   band 10 %) ≥ threshold (65; sensitivity 75/65/55; raised by calibration) **and** acc RMS ≥ 0.4 g,
   1.8–9 Hz, periodicity ≥ 0.3. Threshold +10 for 60 s after walking/running (context, not suppression).
5. **Confirmation** — evidence +1 per candidate window, −1 otherwise. Evidence 12 → **PRE-ALERT**
   (red LED blinking, BLE message, cancellable for 10 s by phone `C` or button) → **ALERT** sent
   automatically. Tonic-like windows (8–20 Hz tremor) in the preceding 30 s add confidence.
6. **After the alert** — one alert per event, `EVENT_END` after 10 s without candidates, 60 s cooldown
   that merges resumed movement into the same event, post-event stillness message, escalation if the
   movement continues 30 s after a cancel, raw 20 s snapshot saved (USB `D` dumps CSV).
7. **Other messages** — possible fall (sample-by-sample `FallDetector`: free fall < 0.6 g for ≥ 60 ms then
   impact ≥ 1.8 g, or a hard impact ≥ 2.8 g, followed by 2 s of stillness; reported about 3 s after the impact
   and not during a convulsive event; during a seizure a second, stricter `FallDetector` — free fall < 0.5 g
   for ≥ 0.23 s then impact ≥ 2 g, no stillness needed — reports `FALL DURING SEIZURE` right away), sensor faults
   (IMU missing / data dropout with automatic re-init / FIFO overrun / clipping), low battery,
   "not worn" after 30 min without any movement — always separate from seizure alerts.

Unit-test results (`pio test -e native`, synthetic wrist signals): tonic–clonic seizure → pre-alert 11 s
and alert 21 s after clonic onset, confidence 99 %, tonic phase recognized, single alert + end +
post-event stillness; **no** pre-alert for rest, walking, running, brushing teeth, a 6 s applause;
fall reported; cancel → no alert, but escalation when shaking continues; calibration raises threshold.

## Embedded design (efficiency)

* **Interrupt-driven, batched sampling**: IMU FIFO + watermark interrupt (`InterruptIn` → `EventFlags`)
  — the MCU wakes 1×/s instead of 52×/s; poll fallback after 1.5 s protects against a missed edge.
* **RTOS threads**: high-priority sensor/DSP thread, main thread for BLE/console; `Mutex` for the ring
  buffer/detector, `Mail` queue for events — every thread blocks (CPU sleeps) when idle.
* **Peripheral power management**: gyro on demand, accelerometer/gyro low-power modes, microphone
  power pin held off, BLE advertising 500 ms, connection interval 100–200 ms.
* **Timers**: LED patterns run from a chain of `LowPowerTimeout`s (CPU wakes only at LED transitions);
  RGB LED active-low GPIOs; IMU powered from a high-drive GPIO.
* **Hardware FPU** for the 256-point FFT/autocorrelation (≈ a few ms per second of data).
* **ADC** with internal 2.4 V reference for the battery divider; `~CHG` pin for charging state.
* **Optional button** on D1 (GPIO interrupt with pull-up) for cancel/acknowledge.

## Hardware verification (XIAO nRF52840 Sense, 2026-11-30)

* IMU: WHO_AM_I 0x6A, no sensor fault at boot; raw stream (`R`) 52 Hz with no gaps, |a| = 1.00–1.05 g at
  rest (gravity), dynamic RMS 0.00–0.02 g when still.
* Gyro gating: gyro switches on when the board is moved (valid °/s data), off again after 20 s of stillness.
* BLE (from a Mac with `tools/ble_monitor.py`): status, demo `T` → PRE-ALERT at 13 s → ALERT at 23 s with
  instructions message, `C` acknowledge, `E` event list, binary alert record, battery service.
* `X` command / "Restart device" button on the phone page: reboots the board (verified over BLE: RESTARTING,
  disconnect, back advertising with READY after ~3 s).
* User tests on the device (2026-12-05): real shaking -> pre-alert/alert, drop -> possible fall, alerts received in nRF Connect and on the spoken-alert page.
* Still to be done by hand: real shaking / daily-activity tests while worn, battery-powered operation, enclosure fit.
* First flash of a new board: if the upload says "No data received", double-tap RST (XIAO-SENSE drive appears) and
  upload again. Without a LiPo attached the battery reading shows the charger voltage (~4.1 V).

## Enclosure

`case_body.stl` (37.2 × 27 mm, 52 mm over the lugs), `board_tray.stl`, `lid.stl` — total height
13.8 mm. A 402030 LiPo (4 × 20 × 30 mm) lies in the bottom pocket, the tray rests on the step above
it, the XIAO sits in the tray with its USB-C port at the side opening (charging/programming without
opening the case), the lid has a light window over the LEDs and the reset button. Lugs: 22 mm inner
spacing, Ø1.1 mm spring-bar holes → any standard **22 mm quick-release watch strap**. Print in
PLA/PETG, 0.2 mm layers, no supports. Battery leads pass through the slot in the tray to the BAT+/BAT−
pads on the underside of the XIAO.
