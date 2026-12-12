# SynapSense

This is an educational prototype, not a medical device. It can't diagnose epilepsy and doesn't measure brain activity. It will miss some seizures and will sometimes alarm when there is no seizure. Never use it in place of supervision, rescue medication or a care plan from a clinician.

## What it is

SynapSense is a wrist band I built to watch for the rhythmic shaking of a convulsive seizure and tell a phone over Bluetooth LE. It also reports some falls.

The board is a Seeed XIAO nRF52840 Sense. Sensing is the on-board LSM6DS3TR-C, a 6-axis IMU, and the nRF52840 sends the alerts. The board and a small LiPo sit in a 3D-printed case on a 22 mm watch strap. Firmware version is 1.0.0 (`FW_VERSION` in `Project/include/config.h`).

## What it detects and what it doesn't

It targets the clonic phase of generalized and focal-to-bilateral tonic–clonic seizures: rhythmic movement at 0.4 g RMS or above, at 1.8–9 Hz, until an evidence count of 12. The comment on that constant calls it about 8 s. Wrist rotation contributes 15 of the 100 score points. A tonic-like phase in the previous 30 s raises confidence: an 8–20 Hz tremor, acceleration RMS between 0.02 g and 0.35 g, held for three windows.

After 10 s with no candidate window it sends an end-of-event message with the duration. If the wrist then stays in the still class for 30 s, it sends a no-movement message. If that stillness never shows up within 3 minutes, the message is skipped.

Falls run on every sample. Outside a seizure, a free fall under 0.6 g for at least 60 ms then an impact of at least 1.8 g, or a hard impact of at least 2.8 g with no free-fall phase, followed by 2 s of stillness, is sent as `POSSIBLE FALL`. That goes out about 3 s after the impact (0.5 s to settle, then 2 s still). If the wrist keeps moving, the stillness timer starts over, and the fall is dropped if the wrist isn't still within 8 s. During a seizure the stillness wait is off. A free fall under 0.5 g for at least 0.23 s and an impact of at least 2 g is sent when the 0.5 s settle ends, as `FALL DURING SEIZURE`.

Absence seizures, focal seizures without large repetitive movement of this arm, isolated myoclonic jerks, and anything that doesn't move the wrist are outside what this can see.

## How it works

```mermaid
flowchart LR
  imu["IMU, 52 Hz"] --> fifo["FIFO, 1 IRQ/s"]
  fifo --> ring["Ring, 19.7 s"]
  ring --> feat["Features, 4.9 s"]
  feat --> det["Detector"]
  det --> out["LED and BLE"]
```

The IMU runs at 52 Hz, ±8 g and ±2000 °/s. Its FIFO raises one interrupt a second (52 samples). If that edge is missed, the sensor thread polls after 1.5 s. Samples go into a 1024-sample ring, 19.7 s at 52 Hz. Once a second the firmware takes the latest 256 samples (4.9 s) and computes features. The gyro turns on when motion in a batch exceeds 0.05 g RMS, and off after 20 s of stillness. The first 0.5 s after gyro power-up is ignored.

On each window, after the per-axis mean is removed:

- dynamic acceleration RMS, peak-to-peak, peak magnitude, and jerk RMS
- gyro RMS, or zero if the gyro was off for any sample in the window
- dominant frequency from a Hann-windowed FFT with a parabolic peak, from 0.5 to 20 Hz
- power from 1.8 to 9 Hz, divided by power from 0.5 to 20 Hz
- periodicity: the best normalized autocorrelation from 1.5 to 10 Hz, after the correlation has gone negative once
- tremor ratio, 8–20 Hz over 0.5–20 Hz
- fraction of samples near full scale
- activity: still (under 0.03 g RMS), light, walk/run (0.6–2.4 Hz, at least 0.08 g, band ratio under 0.5), or vigorous

Peak-to-peak and peak magnitude show up on the USB feature log, and peak magnitude is stored on the event. Jerk is computed and then left unused. The score uses RMS, frequency, band ratio, periodicity, and gyro RMS.

The 0–100 score weights those as energy 35, frequency 20, periodicity 20, rotation 15, and band ratio 10. Each term ramps from 0 to 1: energy across 0.2–1.0 g, periodicity across 0.2–0.6, gyro RMS across 50–300 °/s, band ratio across 0.35–0.75. Frequency ramps up from 1.2 to 1.8 Hz, stays full through 7.5 Hz, and ramps down to 9.5 Hz. If the gyro isn't valid for the whole window, rotation is fixed at half credit. The default threshold is 65.

A window is a candidate when the score clears that threshold and the hard checks pass: RMS at least 0.4 g, dominant frequency 1.8–9 Hz, periodicity at least 0.30. A candidate adds 1. If the episode started within 30 s of a tonic phase, each of its candidate windows adds 1.25. Any other window subtracts 1. Evidence of 12 starts a PRE-ALERT. The red LED blinks, and the phone gets a line that says to send `C`. The cancel window is 10 s (`W` can set 3–60 s). If nobody cancels, the alert is sent on its own.

For 60 s after the latest walk/run window, the threshold is 10 points higher, and detection still runs. One alert goes out per event. After 10 s with no candidate, the end message is sent. For the next 60 s, if evidence climbs back to 12, the movement is merged into the same event. A candidate window 30 s after a cancel alerts anyway (`SEIZURE CONTINUES`). `Y1`, `Y2`, and `Y3` set the base threshold to 75, 65, and 55. `L` for some number of minutes sets the threshold to 5 above the highest score it saw, never under the base and never over 90. The percent on an alert is the average candidate score, plus up to 10 points for a long run and 5 more for a prior tonic phase, capped at 99.

The last eight events stay in RAM. An alert copies the ring so it can be dumped later. IMU failures, FIFO overruns, clipping, low battery, and 30 minutes under 0.006 g RMS each get their own message, kept distinct from a seizure alert.

## Hardware and build

You need a Seeed XIAO nRF52840 Sense, a 402030 LiPo (the cell the case is drawn around; the script comments it as roughly 200–250 mAh), a 22 mm spring-bar strap, and an optional momentary button. The case is a body, a board tray, and a lid with a window over the RGB LED and the charge LED.

The IMU, LED, and battery divider are on the board. The IMU is on the internal I2C bus, SDA P0.7 and SCL P0.27, 7-bit address 0x6A. P1.8 powers it. The FIFO watermark is P0.11. Battery voltage is the on-board 1 MΩ / 510 kΩ divider into P0.31, with P0.14 held low so the divider is enabled. `~CHG` on P0.17 reads low while the cell is charging. Microphone power on P1.10 is held off.

The optional button goes from D1 to GND. `config.h` names that pin P0.3, with the pull-up on. A press is active-low, debounced for 500 ms, and it cancels a pre-alert or acknowledges an alert.

Regenerate the STLs with `Project/enclosure/make_enclosure.py` (the current STLs are already in that folder):

```bash
pip install manifold3d trimesh numpy matplotlib
python Project/enclosure/make_enclosure.py
```

Print PLA or PETG, 0.2 mm layers, 3 walls, no supports. A light lid lets the LEDs through. `Project/tools/requirements.txt` also covers the BLE monitor.

Firmware is PlatformIO, Arduino on Mbed OS, board `seeed-xiao-mbed-nrf52840-sense`, ArduinoBLE 1.3.7. From `Project/`:

```bash
pio run -e xiao                 # build
pio run -e xiao -t upload       # flash over USB-C
pio device monitor -e xiao      # serial console, 115200 baud
```

If the upload port isn't there, double-tap reset so the board enumerates again, then upload. Type `?` in the monitor for the commands.

## Using it

Wear it snug, LED window facing out. A loose strap lowers the acceleration at the IMU, so a real event can sit under the 0.4 g check. The one-page guide says to use the arm that moves most in a seizure, or the dominant arm if you don't know which.

Charge through the USB-C opening. While `~CHG` is low, status text includes `chg` and the low-battery warning stays off. About once a minute, if the reading looks like a cell (3.0–4.4 V) and it isn't charging, a voltage under 3.50 V sends `LOW BATTERY, CHARGE`. It clears above 3.65 V. Under 0.006 g RMS for 30 minutes, it sends a not-worn warning.

| LED | Meaning |
| --- | --- |
| White flash | Boot |
| Green blip every 5 s | Running, phone not connected |
| Blue blip every 5 s | Running, phone connected |
| Red, 200 ms on and 200 ms off | Pre-alert. Send `C` or press the button if you're fine |
| Fast red blink for 30 s, then a short red blip every 2 s | Alert sent. Stays until you acknowledge |
| Two yellow flashes | Pre-alert cancelled |
| Magenta double blip, three times | Device warning, or a possible fall outside a seizure |
| Cyan blip every 2 s | Personal calibration |

## Phone connection with nRF Connect

Scan in nRF Connect and connect to SynapSense. It advertises about every 500 ms and asks for a 100–200 ms connection interval. The service is `7B3A0001-3C2D-4F8E-9A61-5E2B7C9D1A00`, listed first. Show text as UTF-8.

- Event `7B3A0002-3C2D-4F8E-9A61-5E2B7C9D1A00` is one short line per event. A fresh boot reads `READY`.
- Status `7B3A0003-3C2D-4F8E-9A61-5E2B7C9D1A00` is the live line, refreshed once a second while connected, notified when the text changes.
- Command `7B3A0004-3C2D-4F8E-9A61-5E2B7C9D1A00` takes the same text commands as USB.

Nordic UART TX `6E400003-B5A3-F393-E0A9-E50E24DCCA9E` carries the longer text. UART RX `6E400002-B5A3-F393-E0A9-E50E24DCCA9E` accepts commands. Battery Level is `0x2A19` on service `0x180F`.

Each event is also a 20-byte little-endian record on `7B3A0005-3C2D-4F8E-9A61-5E2B7C9D1A00`: type, state, event id, uptime, onset, duration, confidence, frequency times 10, acceleration RMS in mg, battery percent, flags (bit 0 tonic, bit 1 low quality, bit 2 demo). A fault sets the type byte to `0x80` plus the fault code.

Event and status lines look like this. Angle brackets are filled in by the firmware. A demo prefixes the short event line with `DEMO: ` and the longer UART lines with `[DEMO] `. While monitoring, the live state word is `IDLE`.

```
PRE-ALERT <Hz>Hz, C=cancel
SEIZURE ALERT! <Hz>Hz <confidence>%
SEIZURE CONTINUES! <seconds>s
PRE-ALERT CANCELLED
SEIZURE ENDED, lasted <seconds>s
NO MOVEMENT, CHECK WEARER
POSSIBLE FALL, <g>g
FALL DURING SEIZURE, <g>g
LOW BATTERY, CHARGE
IDLE <mg>mg <Hz>Hz <percent>%
```

The longer UART alert is `!! SEIZURE ALERT #<id> !! since <hh:mm:ss>, <seconds> s, <Hz> Hz, <g> g, confidence <percent>%. Battery <percent>%`. That clock is time since the sample stream started. Then:

```
!! SEIZURE #<id> - WHAT TO DO !! Go to the wearer, turn them on their side, time it.
!! SEIZURE #<id> !! Call 911 if over 5 min or no recovery. Send C to acknowledge.
```

Write commands to Command or to UART RX.

| Command | What it does |
| --- | --- |
| `C` | Cancel a pre-alert, or acknowledge an alert. `A` and the button do the same thing. |
| `S` | Status: state, activity, acceleration, battery, gyro, event count, uptime. |
| `E` | Up to the last eight events in memory. |
| `T` | 130 s simulated seizure through the real pipeline, tagged as a demo. |
| `L10` | Calibrate on 10 minutes of normal activity. Another number of minutes works; no number means 10. |
| `Y1`–`Y3` | Sensitivity. Thresholds are 75, 65, and 55. `Y1` is the least sensitive. |
| `W15` | Cancel window of 15 s. Allowed range is 3–60 s. |
| `X` | Restart. Sends `RESTARTING`, waits 500 ms, then resets. |
| `?` | Print the command list. |

`D` dumps CSV on the USB serial port: the ring saved at the last alert, or the current ring if none was saved. The header is `i,ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps,gyro`. The phone gets one line saying the dump went to USB. `F` toggles a feature log and `R` streams raw samples. The help text marks `F`, `R`, and `D` as USB commands; `F` and `R` print only on the serial port.

## Spoken alerts

`Project/frontend/index.html` is a Web Bluetooth page. It subscribes to Event and Status and writes `C` and `X` to Command. `Project/phone/index.html` is the same file.

With GitHub Pages publishing the `main` branch from the repository root, the page is:

https://tommy228265.github.io/ECE-GY-6483-Final-Project/Project/frontend/

Pages isn't enabled on this repo right now, so that link 404s until you turn it on. On an iPhone, open it in Bluefy. The page says that when the browser has no Web Bluetooth. On Android, use Chrome. Tap "Connect to device" and pick SynapSense. Both browsers need a secure page, so a local `file://` open usually can't start Bluetooth.

The page shows a large card and speaks the warning every 5 s until someone taps the button. On a pre-alert, seizure, or fall, that tap writes `C`. Low battery, not worn, sensor fault, and no-movement cards just clear locally. If nobody answers a spoken alarm for 30 s, the page announces a 911 call and counts down 10 s. It says the call is simulated. "See XIAO board status" shows state, movement, frequency, battery, and recent events. "Restart device" writes `X`. Its confirm text says monitoring stops for about 10 seconds, and the page reconnects by itself. Disconnect nRF Connect before using the page, since both want the same connection.

## Limitations

Vigorous rhythmic movement at 1.8–9 Hz can score like a clonic phase. The synthetic shaking case is built to do that, and the way out is to cancel the pre-alert. The host tests' synthetic walk, run, tooth-brushing, and short applause cases don't pre-alert. Those tests only cover the signals in the repo.

Weak movement, movement that isn't rhythmic, or movement that never reaches this wrist misses the 0.4 g, frequency, or periodicity checks. A loose strap shrinks the signal the same way. Off the wrist, the firmware can send the 30-minute not-worn warning, which is a wear check.

The phone hears alerts only while it stays connected. The one-page guide says about 10 m. The firmware doesn't measure range, and it doesn't place a call. The alert text tells a person to call 911 if it lasts over 5 minutes or the wearer doesn't recover. The web page's 911 line is a simulation.

Thresholds were tuned on the simulated signals in `Project/test/test_detector/test_main.cpp`. The one-page guide also describes bench checks (shaking and drops). There's no recorded seizure set in the repo. These numbers still need validation on recorded data.

## Repo layout

```
README.md                          this file
Project/platformio.ini             PlatformIO env xiao
Project/include/config.h           pins, rates, UUIDs, firmware 1.0.0
Project/src/                       IMU, ring, BLE, LEDs, battery, main
Project/lib/SeizureDetector/       features, FFT, detector, falls, synthetic signals
Project/test/test_detector/        host tests on synthetic IMU data
Project/frontend/index.html        spoken-alert page
Project/phone/index.html           same page, second copy
Project/enclosure/                 case script, STLs, preview renders
Project/tools/ble_monitor.py       computer-side BLE monitor (bleak)
Project/tools/requirements.txt     Python deps for the monitor and the case script
Project/docs/onepage.html          one-page user guide
Project/docs/SynapSense_OnePage.pdf
SynapSense_report-2(1).pdf         project write-up
Project 2.zip                      earlier archive of the Project folder
```

The test file says to run `pio test -e native`. `platformio.ini` only defines `xiao`, so that command isn't set up.

## License

There's no LICENSE file in this repo.

TODO: add a license.
