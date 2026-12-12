# SynapSense

**A wrist-worn seizure detection and alerting demo built on the Seeed Studio XIAO nRF52840 Sense.**

SynapSense measures wrist motion with the on-board IMU and recognizes the sustained, rhythmic jerking of a convulsive seizure. It first warns the wearer with a red LED and gives them 5 seconds to cancel with a button. If nobody cancels, it sends an alarm to a phone over Bluetooth Low Energy (BLE). The messages are plain text and can be viewed in real time in LightBlue, a free app on the Apple App Store. The watch case was 3D-printed at the NYU MakerSpace from the [Wearable Case for Seeed Xiao (22 mm Strap)](https://www.printables.com/model/1429770-wearable-case-for-seeed-xiao-22-mm-strap) model [23]. A demo video of the project is available on [Google Drive](https://drive.google.com/drive/u/1/folders/1qzZJuk5PlMIduguetF7YTUbdpR27Lz5l).

> **Educational prototype, not a medical device.** The thresholds come from the literature and were checked with simulated motions by healthy team members. The device has never been tested on a real seizure and must not replace any monitoring recommended by a clinician.

NYU ECE-GY 6483 Embedded Challenge Project, 2026 Fall (Group 5)

**Contributions**

| Member | Contribution |
|---|---|
| Ziyan Zhao (zz10054@nyu.edu) | Overall main-loop logic, sleep and interrupts (`src/main.cpp`); Bluetooth |
| Zhenyu Qian (zq2414@nyu.edu) | IMU data acquisition (`src/acquire/`) and preprocessing; 3D printing |
| Kai Kang (ck4193@nyu.edu) | Feature extraction and detection algorithm (`src/detect/`); hardware soldering and assembly |

![The SynapSense prototype](SynapSense.jpg)

## Contents

1. [Background](#1-background)
2. [Design trade-offs](#2-design-trade-offs)
3. [Hardware and key specifications](#3-hardware-and-key-specifications)
4. [Using the watch](#4-using-the-watch)
5. [LED reference](#5-led-reference)
6. [Bluetooth reference](#6-bluetooth-reference)
7. [Detection algorithm](#7-detection-algorithm)
8. [Firmware architecture](#8-firmware-architecture)
9. [Building and flashing](#9-building-and-flashing)
10. [Validation results](#10-validation-results)
11. [Limitations](#11-limitations)
12. [References](#12-references)

## 1. Background

**What it detects.** Bilateral tonic–clonic seizures: generalized tonic–clonic seizures and focal to bilateral tonic–clonic seizures, in the terminology of the ILAE 2025 classification [4]. These are the seizures for which wrist motion sensing has the strongest evidence [6], and they are the first target named in the course document [1].

A tonic–clonic seizure has two motor phases:

- **Tonic phase, about 10.5 ± 3.6 s** (Freitas 2013 [9]). The body stiffens and the wrist hardly moves; an accelerometer sees only slow drift.
- **Clonic phase, about 49.2 ± 26.8 s** (Freitas 2013 [9]). The limbs jerk rhythmically. The power of wrist acceleration is concentrated at 4–8 Hz (Joo 2017 [7]); the jerks start near 5 Hz and slow down to 0.33–1 Hz before they stop (Nijsen [8]).

SynapSense detects the clonic phase. This has three consequences:

- **No advance warning.** The alarm always comes after the seizure has started: by design, the pre-alert comes 7–9 s into the jerking and the alarm 5 s later, so after a tonic phase of about 10 s the alarm arrives about 22–24 s after onset. That is within the 30 s that patients asked for (Beniczky 2018 [16]).
- **Not detected:** seizures without sustained rhythmic wrist motion, such as absence seizures, focal seizures with impaired consciousness, isolated myoclonic jerks and atonic falls [2][3].
- **No diagnosis.** The device measures motion, not brain activity. It cannot diagnose epilepsy and has not been shown to prevent sudden unexpected death in epilepsy (SUDEP) [5].

**Reference level.** For tonic–clonic seizures, published wrist-worn devices reach a pooled sensitivity of 90.3 % with 1.7 false alarms per 24 hours (Mohamed 2026 meta-analysis [6]). False alarms, not missed seizures, are the main problem of this class of device, and most of the complexity of this design goes into avoiding them. This prototype has not been validated against that level.

**Design principle: a simple idea, engineered professionally.** This is a student demo, not a product, so every mechanism must be explainable in one sentence and must serve a requirement of the course document. The firmware, however, is built like production code: interrupt-driven, asleep when idle, statically allocated, with every parameter in one file together with its source, and with detection logic that does not depend on any hardware.

## 2. Design trade-offs

| Decision | Reason |
|---|---|
| A transparent rule-based detector (gate, score, persistence) instead of a trained classifier | We have no seizure recordings to train or validate a model. Every threshold can be traced to a paper, a datasheet or a short derivation, and can be explained in a demo. |
| Wrist IMU only | The board has no heart-rate or skin sensor, and motion is the best-supported signal for convulsive seizures [6]. The microphone is not used: audio raises privacy concerns and misses quiet events [1]. |
| 52 Hz sampling | Uses the 52 Hz setting of the XIAO's IMU. 52 Hz resolves frequencies up to 26 Hz, far above the 4–8 Hz band, with half the data, bus time and computation of 104 Hz. Published detectors use 25–100 Hz [7][10][11][15]. |
| 4 s window every 1 s, the same at all times | Within the 2–5 s suggested by the course document. Because the timing never changes, "10 windows" always means 10 seconds, so the trigger and reset counts stay valid in every state. |
| Subtract each window's mean instead of calibrating at power-on or tracking orientation | Removes gravity and the gyroscope offset in every window, whatever way the wrist points, and needs no still period at power-on. All features use three-axis norms or sums, so the orientation is never needed. |
| Three cheap intensity features every second; an FFT only for candidate windows | Most of the time the wrist is quiet, and a few sums per window are enough to reject it. |
| One rhythm feature, the dominant frequency | The simplest feature that captures the 4–8 Hz signature. Its weakness is that every spectrum has a peak, even for random motion; the design covers it by also requiring strong motion and 7 s of persistence. |
| Window score as a geometric mean of intensity and rhythm | Both must be high. Strong motion at the wrong rate (running, impacts) or the right rate with weak motion scores low. |
| Trigger at 7 of the last 10 windows; reset when at most 2 of 10 still move above 1 Hz | Shaking for at least 7 s before an alarm comes from a commercial-watch study (Velez 2016 [13]). Separate trigger and reset conditions (hysteresis) are required by the course document and keep the alarm on while the jerks slow down [8]. |
| Two-stage alert: a 5 s pre-alert that the button can cancel, then an alarm that needs no confirmation | A responsive wearer can cancel a false alarm; a cancel button removed 51 % of false alarms in [13]. An unconscious wearer cannot confirm anything, so no response means alarm. |
| Cancel only with the physical button | During a seizure the phone may be out of reach, but the watch is always on the wrist. The BLE link is therefore one-way. |
| One alarm per event, never repeated; an alarm ends after 2 minutes at the latest | The course document asks not to repeat alerts for one continuous event. A whole convulsion lasts 62–75 s on average [10][16], so 2 minutes covers it. |
| Cooldown of 120 s after an alarm, 5 s after a cancel | 120 s follows Johansson 2019 [11]. A cancel shows the wearer is responsive, so monitoring resumes quickly. |
| Personalization learned only from button outcomes | The phone sends no commands, so the only labels are "cancelled" (a false alarm) and "not cancelled" (an alarm). The adaptation is bounded, so one wrong label cannot switch detection off. |
| Learned values kept in Flash; the alarm snapshot only in RAM | S_POS and the templates are about 200 bytes and change once per event, so one Flash page keeps them across restarts. The 20 kB snapshot is replaced at every alarm and never leaves the board, so writing it would only wear the Flash. |
| Text messages on a single notify characteristic, read in LightBlue | No app to write (allowed by the course document); one subscription receives everything; a person can read every message. |
| Connection parameters left to the phone; fastest advertising (20 ms) | Gave the fastest connection and the lowest notification latency in our tests. |
| Monitoring starts only after the phone subscribes | No alarm can be raised before someone is listening. |
| No off-wrist detection | The board has no skin-contact sensor, and an IMU alone cannot tell "not worn" from "worn and still". |
| Static memory; detection code in standard C++ | RAM use is fixed at compile time. The detection modules contain no Arduino or Mbed calls and receive the time as a parameter, so they also run on a PC with synthetic data. |

## 3. Hardware and key specifications

### 3.1 Parts

| Part | Details |
|---|---|
| Controller | Seeed Studio XIAO nRF52840 Sense: Nordic nRF52840 (Arm Cortex-M4F at 64 MHz, 256 KB RAM, 1 MB Flash, Bluetooth LE), on-board LSM6DS3TR-C IMU, RGB LED and Li-ion charger [19] |
| Battery | 3.7 V 220 mAh lithium-polymer cell (502020), soldered to the BAT+ and BAT− pads on the back of the board |
| Button | Right-angle 6 × 6 mm tactile switch between D10 and GND |
| Enclosure | "Wearable Case for Seeed Xiao (22 mm Strap)" by SmonSE [23], 3D-printed at the NYU MakerSpace, with a standard 22 mm quick-release strap |

### 3.2 Key specifications

| Item | Value |
|---|---|
| Motion sensor | ST LSM6DS3TR-C six-axis IMU [18] on the internal I²C bus (`Wire1`, address 0x6A, 400 kHz) |
| Sampling | 52 Hz; accelerometer ±8 g (0.244 mg/LSB), bandwidth ≈ 13 Hz; gyroscope ±2000 dps (70 mdps/LSB); high-performance mode |
| Data path | IMU hardware FIFO in continuous mode; INT1 interrupt every 52 samples (1 s) |
| Data kept on the board | 32 s ring buffer of raw six-axis samples (≈ 20 kB); a copy of these 32 s is frozen at every alarm (≈ 20 kB, RAM only) |
| Learned data | S_POS and up to 3 positive and 3 negative templates (≈ 200 bytes) in one 4 kB page of the internal Flash; written after every cancel or alarm, read at power-on |
| Analysis | 4 s window (208 samples) every 1 s; Hann window and 256-point FFT, 0.20 Hz per bin |
| Seizure rhythm band | Full rhythm score for a dominant frequency of 4–8 Hz |
| Detection delay (by design) | Pre-alert 7–9 s after the rhythmic jerking starts; alarm 5 s later |
| Cancel window | 5 s after the pre-alert |
| Self-check | Every 30 s: battery level and IMU health |
| Bluetooth | BLE peripheral `SynapSense`, 20 ms advertising, one Read + Notify characteristic, UTF-8 text messages of at most 31 bytes |
| Indicators | On-board RGB LED, 7 patterns |
| Input | One push button (cancel) |
| Battery measurement | P0.31 through a 1 MΩ / 510 kΩ divider; 12-bit ADC with the internal 2.4 V reference; 3.5 V = 0 % and low battery, 4.2 V = 100 % |
| Charging | USB-C, on-board BQ25101 charger, 4.2 V cutoff; roughly 5 h from empty for the 220 mAh cell at the default 50 mA |
| Firmware size | RAM 118,792 of 237,568 bytes (50.0 %); Flash 341,976 of 811,008 bytes (42.2 %) |

### 3.3 Pins

All pins are aliased in `include/pins.h`; the code never uses raw numbers.

| Function | nRF52840 port | Name in the board core | Notes |
|---|---|---|---|
| Red, green, blue LED | P0.26, P0.30, P0.06 | `LEDR`, `LEDG`, `LEDB` | Active low |
| Cancel button | P1.15 | `D10` | Internal pull-up; the other leg goes to GND |
| IMU INT1 | P0.11 | `P0_11` | FIFO watermark interrupt |
| IMU power | P1.08 | `PIN_LSM6DS3TR_C_POWER` | High-drive output; the IMU is power-cycled at every initialization |
| IMU I²C | P0.07 (SDA), P0.27 (SCL) | `Wire1` | Internal bus |
| Battery voltage | P0.31 | `PIN_VBAT` | Through the on-board divider |
| Divider enable | P0.14 | `PIN_VBAT_ENABLE` | Driven LOW at all times |

### 3.4 Battery and charging

The battery is built into the watch. To charge it, connect the XIAO board to USB.

## 4. Using the watch

### 4.1 First connection

You need the watch and a phone with **LightBlue** [22] (free, iOS and Android). nRF Connect also works but shows values in hexadecimal by default.

1. **Power on:** the watch starts as soon as it has power, from the built-in battery or USB-C. The **blue LED blinks slowly**: the watch is advertising and waiting for the phone. Detection does not run yet.
2. In LightBlue, tap **SynapSense** in the list of peripherals. If it is missing, pull down to refresh.
3. Open the service starting with `5F680001`, then the characteristic starting with `5F680002`.
4. Change the display format from **Hex** to **UTF-8 String**. This is needed only once; LightBlue remembers it.
5. Tap **Subscribe** (called "Listen for notifications" in some versions).
6. The blue LED stays on for a moment while the IMU starts, and the phone receives `[INIT] PASS` followed by `[BATTERY] xx%`. The **LED turns green**: the watch is monitoring.
7. Strap the watch snugly on the wrist. The non-dominant wrist gives fewer false alarms from tasks such as tooth brushing. Keep LightBlue open on the characteristic page: it shows the messages but does not raise notification banners.

From then on a `[BATTERY]` message arrives every 30 seconds.

### 4.2 When a seizure is suspected

1. **Pre-alert.** The red LED blinks fast and the phone shows `[PRE] CONF: xx Cancel if False`, where xx is the confidence (0–100).
2. **Cancel a false alarm.** If the wearer is fine, pressing the button within 5 seconds sends `[CANCEL] TIME: xx`, the seconds since the pre-alert, and the LED turns green again. Monitoring resumes after 5 seconds.
3. **Alarm.** If nobody presses the button within 5 seconds, the phone shows `[ALARM] n CONF: xx Call 911`, where n is the alarm number, and the red LED blinks slowly. The alarm is sent once and is not repeated; the button has no effect from now on.
4. **End of the event.** When the jerking stops or slows below 1 Hz, or after 2 minutes at the latest, the phone shows a message such as `[COLD] TIME: 74`: in this example the event lasted 74 s from the pre-alert. The LED turns green, and no new pre-alert is raised for the next 120 seconds.

The watch never contacts anyone by itself. `Call 911` is an instruction for the person reading the phone. For seizure first aid, refer to the CDC's recommendations [17]; as a student demo, this project does not give more specific instructions.

### 4.3 Demo video

A recorded demo of the watch: [demo video (Google Drive)](https://drive.google.com/drive/u/1/folders/1qzZJuk5PlMIduguetF7YTUbdpR27Lz5l).

## 5. LED reference

| Pattern | Meaning | Ends when |
|---|---|---|
| Blue, slow blink | Powered on, advertising, waiting for the phone to subscribe | The phone subscribes |
| Blue, steady | Starting the IMU (a few tens of milliseconds, barely visible) | Initialization done |
| Green, steady | Monitoring; also shown while confirming a candidate and during cooldown | – |
| Green steady, blue slow blink | Monitoring, Bluetooth link lost | The phone reconnects and subscribes |
| Red and green slow blink (looks yellow) | Device fault: IMU not responding, lost samples, clipping, or low battery | The fault clears (see section 7.9) |
| Red, fast blink | Pre-alert: the button can still cancel | Cancelled, or 5 s pass |
| Red, slow blink | Alarm sent | The motion subsides, or 2 minutes pass |

- **When several apply, only the highest priority is shown:** pre-alert > alarm > device fault > Bluetooth lost > monitoring.
- **Fast blink** is 5 times per second (100 ms on, 100 ms off); **slow blink** is once per second (500 ms on, 500 ms off). The difference shows at a glance whether a cancel is still possible.
- **Red appears only from the pre-alert on,** not when a single candidate window shows up. Candidate windows are common in everyday vigorous motion, and a red light at that point would look like a false alarm.
- The patterns are driven by an Mbed `Ticker` interrupt every 100 ms; the main loop only selects the mode.
- The small charge LED next to the USB connector is controlled by the charger chip, not by the firmware.

## 6. Bluetooth reference

The watch is a BLE peripheral and the phone is the central. **Communication is one-way:** the watch only sends; it accepts no commands.

### 6.1 GATT table

| Item | Value | Properties | Content |
|---|---|---|---|
| Device name | `SynapSense` | – | Sent in the scan response; the service UUID is in the advertising packet |
| Service | `5f680001-514a-45d8-a893-73fcf61742a4` | – | – |
| Message characteristic | `5f680002-514a-45d8-a893-73fcf61742a4` | Read, Notify | Every message, UTF-8 text, at most 31 bytes |

The UUIDs were generated randomly for this project. There is only one characteristic, so a single subscription receives everything.

### 6.2 Link parameters

| Parameter | Value |
|---|---|
| Advertising interval | 20 ms, the fastest interval recommended by Apple's accessory guidelines [20]. Advertising stops automatically while connected and restarts after a disconnect. |
| Connection interval, supervision timeout | Not requested: the phone's defaults are used, which gave the fastest connection and the lowest latency in our tests. |
| Security | No pairing and no encryption: anyone nearby can subscribe. |
| Message length | Up to 31 bytes. A notification carries at most MTU − 3 bytes; phones negotiate a larger MTU when they connect (a Mac measured 247). A phone that kept the default MTU of 23 would receive only the first 20 bytes. |
| Connections | One central at a time. |

### 6.3 Messages

Every message starts with its type in square brackets, followed by integers only. Messages carry no clock time: LightBlue timestamps each one when it arrives.

**Start-up and self-check messages**

| Message | When it is sent |
|---|---|
| `[INIT] PASS` | Right after the phone subscribes, when the IMU started successfully |
| `[INIT] FAIL` | Right after the phone subscribes, when the IMU did not start. The watch keeps running and retries the IMU every 5 seconds. |
| `[BATTERY] xx%` | At every self-check: once right after `[INIT]`, then every 30 seconds |
| `[BATTERY] LOW` | Replaces the message above once the battery has been below 3.5 V while not on USB; kept until restart |
| `[FAIL] IMU` | At a self-check, after the battery message, if the IMU is not responding or lost or clipped samples since the previous self-check |

**Seizure event messages**

| Message | When it is sent | Fields |
|---|---|---|
| `[PRE] CONF: xx Cancel if False` | Pre-alert | Confidence 0–100; instruction to cancel a false alarm |
| `[CANCEL] TIME: xx` | The button was pressed during the pre-alert | Seconds from the pre-alert to the press |
| `[ALARM] n CONF: xx Call 911` | 5 s passed without a cancel | Alarm number since power-on (capped at 99); confidence; instruction |
| `[COLD] TIME: xx` | After an alarm, when the motion subsided or the 2-minute limit was reached | Seconds since the pre-alert, i.e. the length of the event |

- **No self-check messages during a pre-alert or an alarm,** so event messages are never interleaved with battery reports.
- **`[PRE]` and `[ALARM]` carry no time** because they are always sent 0 s and 5 s into the event.
- **The confidence** is the mean window score of the last 10 seconds, corrected by the learned templates (section 7.6). It is information for the reader, plays no part in triggering, and is not a probability.
- Times are capped at 9999 s. The longest message, `[PRE] CONF: 100 Cancel if False`, is exactly 31 bytes.

**Message order in LightBlue during a demo**

```
[INIT] PASS                       phone just subscribed
[BATTERY] xx%
[PRE] CONF: xx Cancel if False    red fast blink
[CANCEL] TIME: xx                 button pressed, back to green
[BATTERY] xx%
[PRE] CONF: xx Cancel if False    red fast blink
[ALARM] n CONF: xx Call 911       nobody pressed, red slow blink
[COLD] TIME: 74                   motion stopped; in this example the event lasted 74 s; back to green
[BATTERY] xx%
```

## 7. Detection algorithm

![SynapSense processing procedure](procedure.jpg)

Data is processed once per second. Most of the time only three cheap intensity features are computed; the FFT runs only for windows that pass the candidate gate. The window length and the step never change, in normal monitoring or during an event; only the state of the state machine differs.

### 7.1 Acquisition (`src/acquire/`)

- **The IMU samples by itself.** It writes each six-axis sample (gyroscope x, y, z, then accelerometer x, y, z; 12 bytes) into its 4 kB hardware FIFO at 52 Hz. The sampling rhythm therefore does not depend on how busy the MCU is.
- **One interrupt per second.** When 52 samples (312 FIFO words) are stored, the IMU raises INT1 (P0.11). The interrupt handler only sets a flag and wakes the main loop, which reads the whole batch over I²C in 240-byte chunks (20 samples each) in about 16 ms.
- **Missed interrupts cannot stall the data.** INT1 stays high while a full batch is still unread, so a missed rising edge would never come back. The main loop therefore checks the INT1 level before it sleeps, and it polls the FIFO itself if 1.5 s pass without a read.
- **Ring buffer.** Each batch is appended to a 32 s ring buffer of raw integers in RAM (1664 samples × 12 bytes ≈ 20 kB). Units are converted only when features are computed.
- **Own register-level driver.** The Seeed library is written for the older LSM6DS3 and sets a `CTRL4_C` bit that has a different meaning on the LSM6DS3TR-C, so the driver writes every register itself [18].
- **Power-up sequence,** used at boot and for every retry: drive the IMU power pin (P1.08) with high drive, switch the IMU off for 10 ms, on again, wait 35 ms, check `WHO_AM_I` = 0x6A, software reset, then write the configuration below. The first batch after power-up holds start-up transients and is discarded.

| Register | Value | Meaning |
|---|---|---|
| `CTRL3_C` (12h) | `0x01`, then `0x44` | Software reset; then block data update and address auto-increment |
| `CTRL1_XL` (10h) | `0x3E` | Accelerometer 52 Hz, ±8 g |
| `CTRL2_G` (11h) | `0x3C` | Gyroscope 52 Hz, ±2000 dps |
| `CTRL4_C` (13h) | `0x00` | Default |
| `FIFO_CTRL5` (0Ah) | `0x00` | Bypass mode: empties the FIFO |
| `FIFO_CTRL1`, `FIFO_CTRL2` (06h, 07h) | `0x38`, `0x01` | Watermark of 312 words |
| `FIFO_CTRL3` (08h) | `0x09` | Store gyroscope and accelerometer, no decimation |
| `FIFO_CTRL4` (09h) | `0x00` | Default |
| `INT1_CTRL` (0Dh) | `0x08` | FIFO watermark on INT1 |
| `FIFO_CTRL5` (0Ah) | `0x1E` | FIFO at 52 Hz, continuous mode |

**Faults handled by the acquisition code:**

| Problem | Detected by | Reaction |
|---|---|---|
| FIFO overrun (main loop late by more than about 6.5 s) or misalignment | `FIFO_STATUS` overrun flag, or a pattern that does not start at gyroscope x | Restart the FIFO, clear the ring buffer, report sample loss |
| I²C read failing halfway through a batch | Short read | Same as above: a half-read sample must not be joined to later data |
| Clipping | 3 or more samples in one batch with an axis at ±32000 or beyond (98 % of full scale) | Report clipping |
| IMU not responding | No data for 3 s, or initialization failed | Mark the IMU as down; repeat the power-up sequence every 5 s |

Any data gap clears the 10-window history while monitoring or confirming. A running pre-alert or alarm carries on.

### 7.2 Windows and preprocessing

- **Window and step.** Every time 52 new samples have arrived (the step, 1 s), the latest 208 samples (the window, 4 s) are copied from the ring buffer. Consecutive windows overlap by 3 s. If the main loop ever fell behind, the missed windows are computed in order.
- **Units.** Acceleration × 0.000244 gives g; angular rate × 0.070 gives dps [18].
- **Remove each window's mean, per axis.** At rest the accelerometer reads about 1 g of gravity and the gyroscope a few dps of offset; both stay constant over 4 s, whereas jerking oscillates around the mean. Subtracting the mean leaves only the motion. This works whatever the orientation of the wrist, so no calibration and no still period are needed at power-on.
- **High frequencies** above about 13 Hz are removed by the accelerometer's own low-pass filter.

### 7.3 Features (`src/detect/features.cpp`)

ā and ω̄ are the window means of acceleration and angular rate; ‖·‖ is the norm of a three-axis vector; N = 208; f_s = 52 Hz.

| Feature | Definition | Unit | Measures |
|---|---|---|---|
| `acc_rms` | √( mean ‖a[n] − ā‖² ) | g | How strong the motion is |
| `var_rate` | f_s × mean ‖a[n] − a[n−1]‖ | g/s | How fast the acceleration changes from sample to sample |
| `gyro_rms` | √( mean ‖ω[n] − ω̄‖² ) | dps | How strong the wrist rotation is |
| `dom_freq` | Frequency with the most power in 0.5–12 Hz | Hz | The rhythm of the motion |

**Dominant frequency** (computed only for windows that pass the gate):

1. For each accelerometer axis, subtract the mean, multiply by a Hann window w[n] = 0.5 (1 − cos(2πn / (N − 1))), zero-pad to 256 points and run a radix-2 FFT. The Hann window tapers both ends of the 4 s piece to zero and reduces spectral leakage.
2. Add the power spectra of the three axes, P(f) = |X(f)|² + |Y(f)|² + |Z(f)|², which does not depend on how the watch is worn. (The FFT is not taken of the acceleration magnitude: the magnitude is nonlinear, and a swing perpendicular to gravity would appear at twice its frequency.)
3. Bins are 52 / 256 ≈ 0.20 Hz apart. Take the strongest bin in 0.5–12 Hz and refine it by parabolic interpolation over its two neighbours. On synthetic sine waves the error is below 0.15 Hz between 1.5 and 11 Hz.

### 7.4 Candidate gate

A window is a candidate only if **all three** intensity features reach their thresholds. The gate only filters out near-stillness to save the FFT; it never triggers anything by itself.

| Threshold | Value | Origin |
|---|---|---|
| `acc_rms` | ≥ 0.10 g | Motion threshold of Johansson 2019 [11] |
| `var_rate` | ≥ 2.0 g/s | A 3.5 Hz sine with 0.1 g RMS: 5.66 × 3.5 × 0.1 ≈ 1.98 g/s |
| `gyro_rms` | ≥ 15 dps | A ±1° rotation at 3.5 Hz: 4.44 × 3.5 × 1 ≈ 15.5 dps (±1° is an estimate) |

For a sine of frequency f, acceleration amplitude A and rotation amplitude Θ: acc_rms = A / √2, var_rate = 4Af ≈ 5.66 f × acc_rms, and gyro_rms = √2 π f Θ ≈ 4.44 f Θ. 3.5 Hz is used because it is the lowest frequency that can still score (section 7.5), and slower motion of the same amplitude gives smaller values.

### 7.5 Window score (`src/detect/classifier.cpp`)

Each intensity feature is mapped to 0–1 by a ramp, r(x) = clamp((x − lo) / (hi − lo), 0, 1). The low ends equal the gate thresholds, so a window that just passes the gate scores 0 there.

| Feature | lo (score 0) | hi (score 1) | Weight |
|---|---|---|---|
| `acc_rms` | 0.10 g | 0.40 g | 0.40 |
| `var_rate` | 2.0 g/s | 8.0 g/s | 0.30 |
| `gyro_rms` | 15 dps | 80 dps | 0.30 |

The **rhythm score S_R** is a trapezoid of the dominant frequency:

| dom_freq | S_R |
|---|---|
| ≤ 3.5 Hz | 0 |
| 3.5–4 Hz | rises linearly from 0 to 1 (a margin so the score does not jump at 4 Hz) |
| 4–8 Hz | 1 (seizure band, Joo 2017 [7]) |
| 8–10 Hz | falls linearly from 1 to 0 |
| ≥ 10 Hz | 0 |

```
S_I = 0.40 r(acc_rms) + 0.30 r(var_rate) + 0.30 r(gyro_rms)     intensity score
S   = sqrt(S_I × S_R)                                             window score; 0 if the gate failed
hit = gate passed and S ≥ S_POS                                   S_POS starts at 0.55
```

The geometric mean needs both parts: S_I = 0.5 with S_R = 1 gives S = 0.71, but strong motion at 2.5 Hz (running) scores 0. A single hit window triggers nothing; it only counts toward persistence.

### 7.6 Persistence, reset and confidence

The classifier remembers the last 10 windows (10 seconds). Each window is marked twice:

- **hit**: passed the gate and S ≥ S_POS (strong and rhythmic at 4–8 Hz);
- **still moving**: passed the gate and dom_freq ≥ 1 Hz (rhythmic motion at any rate above 1 Hz).

| Rule | Condition |
|---|---|
| Trigger (pre-alert) | At least **7 hits** in the last 10 windows; **6** if the current candidate closely matches a past alarm, **9** if it closely matches a past cancel (section 7.8) |
| Reset (end of an alarm) | At most **2** of the last 10 windows still moving |

This is hysteresis: triggering needs strong 4–8 Hz motion for 7 of 10 seconds, while staying in alarm only needs motion above 1 Hz. A convulsion that slows from 5 Hz to 2 Hz keeps the alarm on until it has nearly stopped.

**Confidence** = 100 × the mean score of the last 10 windows (missing windows count as 0), plus up to +15 for resembling a past alarm or minus up to 30 for resembling a past cancel, clamped to 0–100. With the initial values, the lowest confidence at the moment of triggering is about 39 (7 windows at exactly 0.55). It is only reported to the phone.

### 7.7 State machine

| State | Meaning | LED |
|---|---|---|
| `INI` | Power-on, waiting for the phone, starting the IMU | Blue blinking, then steady |
| `MON` | Monitoring | Green |
| `CFM` | Confirming: hit windows are present in the last 10 | Green |
| `PRE` | Pre-alert: can be cancelled for 5 s | Red fast blink |
| `ALR` | Alarm sent, waiting for the motion to subside | Red slow blink |
| `CLD` | Cooldown: no new trigger; the review runs on entry | Green |

```mermaid
flowchart TD
  Ini["INI: power-on, wait for phone, start IMU"] -->|"phone subscribed"| Mon["MON: monitoring"]
  Mon -->|"a hit window appears"| Cfm["CFM: confirming"]
  Cfm -->|"no hit left in the last 10 windows"| Mon
  Cfm -->|"7 of 10 hits (6 or 9 with templates)"| Pre["PRE: pre-alert, red fast blink"]
  Pre -->|"button within 5 s"| Cld["CLD: cooldown, review on entry"]
  Pre -->|"5 s without cancel"| Alr["ALR: alarm, red slow blink"]
  Alr -->|"at most 2 of 10 still moving, or 2 min"| Cld
  Cld -->|"120 s after an alarm, 5 s after a cancel"| Mon
```

- **No cancel means alarm.** Data is ignored during the pre-alert: the wearer may be unconscious, so nobody has to confirm anything.
- **The alarm is sent once.** The button does nothing during the alarm, and the red LED blinks slowly until the reset.
- **During cooldown** acquisition and windows continue, but nothing can trigger and nothing is learned.
- **Snapshot.** At the alarm, the whole 32 s ring buffer is copied together with the alarm time and number. The alarm comes 12–14 s after the jerking starts, so these 32 s reach back before the clonic phase and cover the tonic phase. The snapshot lives in RAM only and is overwritten by the next alarm.

### 7.8 Review at cooldown: templates and threshold adaptation (`src/detect/template.cpp`)

The course document asks the confirmation stage to compare the pattern with a learned, user-specific signature, and to tune thresholds to the individual. The review does both at the moment cooldown starts; it takes tens of microseconds.

**Template vector**: four numbers in 0–1, averaged over all hit windows of an event (from the first hit in `CFM` to the end of the event):

```
v = [ n(acc_rms), n(var_rate), n(gyro_rms), dom_freq / 12 Hz ]
n(x) = clamp((x − lo) / (2 (hi − lo)), 0, 1)        lo and hi as in section 7.5
similarity(u, v) = 1 − sqrt(mean((u_i − v_i)²))     1 means identical
```

- n(x) uses twice the scoring range, so two events that are both intense but to different degrees can still be told apart.
- Dividing dom_freq by 12 Hz (the top of the search range) keeps all four components in 0–1, so the frequency does not dominate the distance.
- Cosine similarity is not used: it compares only direction, so mild and violent shaking in the same proportions would look identical.

**Learning.** An alarm that was not cancelled becomes a positive template; a cancelled pre-alert becomes a negative one. Each kind keeps at most 3 templates (top-3). A new vector at least 0.90 similar to a stored template of the same kind is merged into it by a count-weighted average; otherwise it takes a free slot, or replaces the template merged the fewest times (the least recently updated among equals).

**Use during confirmation.** The candidate's mean vector is compared with both kinds:

| Best similarity | Required hits | Confidence correction |
|---|---|---|
| ≥ 0.95 to a positive template | 6 instead of 7 | +15 |
| ≥ 0.95 to a negative template (and not to a positive one) | 9 instead of 7 | −30 |
| 0.85–0.95 | 7 | Scaled linearly between 0 and the full correction |
| Below 0.85 | 7 | None |

A negative template can only delay an alarm, never block it: 9 of 10 is still reachable, so one mistaken cancel cannot silence a type of seizure for good.

**Threshold adaptation.** Only S_POS adapts, by 0.02 per event, kept within 0.45–0.70:

- after a cancel, S_POS increases by 0.02 (stricter);
- after an alarm whose hit windows averaged less than S_POS + 0.10, S_POS decreases by 0.02 (it barely triggered, so be looser).

The gate thresholds, the trigger counts and the S_POS limits never change.

**Persistent storage (`src/system/storage.cpp`).** What the watch has learned is kept in the MCU's non-volatile memory. Right after every review, S_POS and the templates (about 200 bytes) are written to one 4 kB page of the nRF52840's internal Flash, and at power-on they are read back. They therefore survive restarts, power loss and firmware updates: the page lies in the application-data area that the bootloader keeps when new firmware is flashed.

- The page is written once per event. Erasing it halts the CPU for about 90 ms; in our tests no BLE notification was lost and the link stayed up.
- The record carries a format version and a checksum. If either does not match, for example after a write cut short by power loss, the watch starts from the initial values.
- To start over from the initial values, increase `STORAGE_VERSION` in `include/config.h` and flash the firmware again.

### 7.9 Self-check and device faults (`src/system/health.cpp`)

Every 30 seconds the watch reads the battery voltage, collects the faults seen since the last check and sends the result. The check is skipped during a pre-alert or an alarm.

| Fault | Criterion | Message | Duration |
|---|---|---|---|
| IMU not responding | Initialization failed, or no data for 3 s | `[FAIL] IMU` | Until the IMU recovers |
| Sample loss | FIFO overrun or misalignment, or an I²C read failed halfway | `[FAIL] IMU` | Reported once, then cleared |
| Clipping | 3 or more clipped samples in one batch | `[FAIL] IMU` | Reported once, then cleared |
| Low battery | Below 3.5 V while not on USB power | `[BATTERY] LOW` | Latched until restart |

- **Battery level** = linear map from 3.5 V (0 %) to 4.2 V (100 %), a rough guide only. The voltage is the average of 8 ADC readings × 2.4 V / 4096 × 1510 / 510 × 1.022; the last factor was calibrated against a multimeter.
- **USB power** is detected directly by the nRF52840 USB regulator. While it is present, low battery is not evaluated.
- **The gyroscope is not reported separately:** it sits on the same chip as the accelerometer.
- **Faults are reported separately from seizure events,** as the course document requires: faults use `[FAIL]` / `[BATTERY] LOW` and the yellow LED; seizure events use only red.
- **A lost Bluetooth link is not a fault;** it only adds the blue blink.

### 7.10 Where the numbers come from

| Literature | Value used |
|---|---|
| Seizure wrist acceleration has most power at 4–8 Hz; everyday activity stays below 4 Hz (Joo 2017 [7]) | Full rhythm score at 4–8 Hz, zero below 3.5 Hz |
| Clonic jerks slow to 0.33–1 Hz before stopping (Nijsen [8]) | A window counts as still moving while dom_freq ≥ 1 Hz |
| Shaking for at least 7 s before an alarm (Velez 2016 [13]) | 7 hits in 10 windows |
| Motion threshold of 0.1 g; band-pass 0.25–13 Hz; 120 s pause after a detection (Johansson 2019 [11]) | Gate at 0.10 g; IMU low-pass ≈ 13 Hz plus mean removal, search 0.5–12 Hz; 120 s cooldown |
| A whole convulsion lasts 62–75 s on average (Theodore 1994 [16], Böttcher 2021 [10]) | Alarm limited to 2 minutes |
| Analysis windows of 1–10 s in published detectors [10][11][12] | 4 s window, within the course's 2–5 s |
| Patients want an alarm within 30 s (Beniczky 2018 [16]); published delays range from a median of 17 s to a mean of 55 s [12][16] | About 22–24 s from seizure onset |
| A cancel button removed 51 % of false alarms (Velez 2016 [13]) | 5 s cancel with the button |
| Typical false-alarm sources: tooth brushing, clapping, hand washing, stirring, stepper machines, bumpy car rides [10][13][16] | Tested in the field (section 10); cancel button and negative templates |
| Mattress sensors require 10–16 s of persistence (Arends 2018 [14]) | Not adopted: the 7 s of the wrist-worn study keeps the alarm within 30 s |
| OpenSeizureDetector: 25 Hz, 5 s FFT windows, 3–8 Hz power and its share of the spectrum, warning after 2 windows and alarm after 3 [15] | The closest open design and our starting point |

The literature gives no typical acceleration amplitudes of seizures, no gyroscope signatures and no cancel-window lengths of commercial devices, so the corresponding values (marked 〔EST〕 in `config.h`) are estimates.

**Source tags in `include/config.h`.** Every constant carries its unit and one of these tags:

| Tag | Meaning |
|---|---|
| 〔SPEC〕 | Datasheet, schematic or protocol value |
| 〔REF〕 | From a published paper or official source |
| 〔DERIV〕 | Derived from other values; the formula is next to it |
| 〔MEAS〕 | Measured on this board |
| 〔DEF〕 | Our design choice; needs no calibration |
| 〔EST〕 | Engineering estimate without a direct source |

## 8. Firmware architecture

### 8.1 Repository layout

The code is organized by grading item, so every item points to one folder.

```
platformio.ini            Item 3: PlatformIO project (board, toolchain, ArduinoBLE)
include/
  config.h                every threshold, timing and BLE constant, with unit and source tag
  pins.h                  pin aliases; the comments give the official names of the board core
  types.h                 ImuSample, FeatureVector, State, EventType, DetectionEvent
src/
  main.cpp                setup, main loop, event handling, LED priority, sleep scheduling
  acquire/                Item 4: IMU acquisition and the on-board data window
    imu_driver.*            register-level LSM6DS3TR-C driver: power-up, FIFO, INT1, batch read
    fifo_decode.h           FIFO status parsing, sample decoding, clipping check
    sample_buffer.*         32 s ring buffer, 4 s window copy, alarm snapshot
  detect/                 Item 5: signal processing and classifier (standard C++ only)
    dsp.*                   Hann window, radix-2 FFT, parabolic peak interpolation
    features.*              window to FeatureVector; candidate gate; dominant frequency
    classifier.*            window score, persistence, confidence, state machine, S_POS adaptation
    template.*              template vectors, similarity, top-3 stores, review
  ble/                    Item 6: Bluetooth notifications
    ble_link.*              GATT service, advertising, polling, sending
    message.*               message formats
  system/                 Item 7: LED, timers, GPIO interrupts, ADC, Flash
    led.*                   LED patterns driven by an Mbed Ticker interrupt
    button.*                falling-edge interrupt with Timeout debounce
    battery.*               battery voltage through the ADC; USB power detection
    health.*                fault collection and the 30 s self-check
    storage.*               S_POS and templates in one page of internal Flash (Mbed FlashIAP)
```

**Item 7, class capabilities used:** GPIO interrupts (IMU INT1 and the button), timers (`Ticker` for the LED patterns, `Timeout` for debouncing), the RGB LED, the ADC (battery), the IMU hardware FIFO, interrupt-driven sleep (`rtos::EventFlags`), and the internal Flash for the learned data (`mbed::FlashIAP`).

### 8.2 Main loop

```
setup()   LED -> wake hooks -> button -> battery -> classifier + learned state from Flash
          -> BLE advertising -> wait for the phone to subscribe -> start IMU -> [INIT]
          -> first self-check -> LED

loop()    blePoll()            handle BLE events: connect, disconnect, subscribe
          serviceImu()         if INT1 fired, INT1 is still high, or 1.5 s passed:
                                 read the FIFO -> ring buffer -> one window per 52 new samples
                                 -> extractFeatures() -> classifier.update() -> handle the event
          classifier.tick()    5 s cancel window, 2 min alarm limit, cooldown
          button pressed?      classifier.onButton() -> handle the event
          serviceSelfCheck()   every 30 s, skipped during PRE and ALR
          ledSetMode()         by priority
          sleepUntilWork()     sleep until INT1, the button, or the nearest deadline
```

"Handle the event" means sending the matching BLE message and refreshing the LED; for an alarm it also freezes the snapshot, and after a cancel or the end of an alarm it saves the learned state to Flash. A diagram of the same flow sits at the end of `src/main.cpp`.

**Sleep and wake-up.**

- The loop ends by blocking on an `rtos::EventFlags` object; when every thread waits, the RTOS puts the CPU to sleep until an interrupt.
- The IMU interrupt and the button (after debouncing) each set a flag. A flag set while the loop was busy makes the next wait return at once, so no event is lost.
- The wait lasts until the nearest deadline: the 1.5 s IMU fallback poll (or the 5 s retry while the IMU is down), the classifier timers (`Classifier::msUntilTick()`), and the next self-check. The loop does not sleep at all while INT1 is still high.
- While a phone is connected but not yet subscribed, it asks a series of questions about the services, and each is answered only inside `BLE.poll()`. In that phase the loop sleeps inside `BLE.poll(ms)` instead, so every question is answered at once; a reconnect takes 1.1–1.3 s.
- In normal monitoring the CPU therefore wakes once per second, reads one batch (about 16 ms), computes one window and sleeps again. LED blinking needs no wake-up of the main loop.

### 8.3 Rules the code follows

- **Interrupts and timer callbacks only set flags, count, or write GPIO.** All I²C, BLE and logic runs in the main loop. There are no extra threads, and the only fixed delays are the 10 ms + 35 ms of the IMU power-up.
- **Static allocation only:** no `new` and no `malloc`; RAM use is known at compile time.
- **All tunable values live in `include/config.h`,** each with a unit and a source tag (section 7.10).
- **Hardware-independent modules:** `src/detect/`, `src/acquire/sample_buffer.*` and `src/ble/message.*` include no Arduino or Mbed headers. The classifier never reads a clock; the caller passes the time in milliseconds.
- **Warnings:** project sources are compiled with `-Wall -Wextra` and build without warnings.

## 9. Building and flashing

### 9.1 Toolchain

| Item | Value |
|---|---|
| Build system | PlatformIO (VS Code extension or the `pio` command line) |
| Platform | Seeed `platform-seeedboards` 1.1.1, board `seeed-xiao-mbed-nrf52840-sense` ("Seeed Studio XIAO nRF52840 Sense mbed", the board named in the course document) |
| Framework | Arduino over Mbed OS (`framework-arduino-mbed` 2.9.2) |
| Compiler | GNU Arm Embedded 10.3.1 (`toolchain-gccarmnoneeabi@1.100301.220327`) |
| Library | ArduinoBLE ^2.1.0 [21] |

Everything is pinned in `platformio.ini`; the first build downloads it.

### 9.2 Commands

```bash
pio run                 # build
pio run -t upload       # build and flash over USB-C
```

The board core always runs USB CDC, so PlatformIO can reset the board into its bootloader for every upload.

### 9.3 Troubleshooting

- **Every upload on macOS ends with "Timed out waiting for acknowledgement".** In System Settings, Privacy & Security, set "Allow accessories to connect" to "Always". With "Ask for new accessories", the board in bootloader mode is treated as a new accessory and gets no serial port; PlatformIO may still print SUCCESS.
- **An interrupted upload leaves the board in the bootloader** (an `XIAO-SENSE` drive appears, the LED stays dark, further uploads fail with "No data received"). Unplug USB for 3 seconds, plug it back in and flash directly:

  ```bash
  ~/.platformio/penv/bin/python ~/.platformio/packages/tool-adafruit-nrfutil/adafruit-nrfutil.py dfu serial \
    -p /dev/cu.usbmodem101 -b 115200 --singlebank -pkg .pio/build/xiao_nrf52840_sense_mbed/firmware.zip
  ```

- **Only one BLE central at a time.** Once connected, the watch stops advertising, so a second phone or computer cannot see it.

**Pin-naming pitfalls of the Mbed core:**

- `D10` has the numeric value 11, not 10 (D6–D10 are shifted by one because 6 is `PIN_VBAT`). Always write `D10`.
- Arduino functions (`pinMode`, `digitalWrite`, `analogRead`) take pin numbers such as `D10` or `LEDR`; Mbed classes (`InterruptIn`, `DigitalOut`) take port names such as `P1_15`.
- The LEDs light when the pin is LOW. `LED_BUILTIN` is the red LED.
- The IMU is on `Wire1`, not `Wire` (which is the external bus on D4 and D5). `Wire1` receives at most 256 bytes per read without checking the length, hence the 240-byte chunks. Each `Wire1.begin()` allocates a new bus object, so the driver calls it only once.

## 10. Validation results

All tests used healthy team members and simulated motion. They show that the firmware works as designed, not how it performs on real seizures.

**Field test** (2026-12-06, watch worn on the moving wrist during daily activities; a field-test build with the same acquisition and feature code reported per-activity statistics). Dominant frequency and score are counted over gated windows:

| Activity | dom_freq p50 / p90 / max | Score S p50 / p90 / max | Pre-alert |
|---|---|---|---|
| Treadmill jog, 3.5 mph | 2.50 / 2.60 / 2.61 Hz | 0 / 0 / 0 | No |
| Daily activity and walking (two segments) | 0.83–0.94 / 1.66–1.83 / 1.91 Hz | 0 / 0 / 0 | No |
| Tooth brushing | 2.50 / 3.26 / 4.24 Hz | 0 / 0 / 0.94 | No |
| Drumming | 4.71 / 5.69 / 6.10 Hz | 1.00 / 1.00 / 1.00 | Yes |

- Everyday motion stays below 3.5 Hz, so its rhythm score and window score are 0. The 2.5 Hz of jogging is the step rate; walking shows the arm swing near 0.9 Hz and the step rate near 1.8 Hz.
- Tooth brushing reached 4 Hz only in a few windows, far from 7 hits in 10.
- Drumming is strong rhythmic motion at 4–8 Hz, the same signature as clonic jerks, so it raises a pre-alert by design; the button cancels it.
- No clipping, sample loss or IMU restart in any segment.

## 11. Limitations

- **No clinical validation.** The thresholds are literature values and estimates checked with simulated motion; the real detection and false-alarm rates are unknown.
- **The clonic phase is required.** Seizures without sustained rhythmic wrist motion are missed, and an alarm always comes after the seizure has started. If the jerks start below 4 Hz, hits only accumulate once they reach the 4–8 Hz band.
- **Strong rhythmic activities at 4–8 Hz raise pre-alerts,** e.g. drumming, and possibly fast tooth brushing. The button cancels them; a negative template then requires 9 hits. If the activity continues, it pre-alerts again after about 12–14 s.
- **A pre-alert becomes an alarm even if the motion stops** during the 5 s; the design prefers an extra alarm to a missed one.
- **An alarm that was not cancelled is learned as a positive template,** even if it was a false alarm (for example, the watch shaken in a bag). The S_POS limits and the minimum of 6 hits bound the effect. Because learning is kept in Flash, such a template also stays after a restart until it is replaced.
- **The alarm snapshot is kept in RAM only:** it is lost at restart and is not exported.
- **Bluetooth:** no pairing or encryption; messages sent while disconnected are lost; the phone must reconnect and subscribe after every restart; LightBlue shows messages only inside the app, without banners or sound; the range is limited.
- **No off-wrist detection,** so a watch lying on a table looks like a calm wearer.
- **The battery percentage is a linear approximation;** battery life has not been measured.

## 12. References

**Course and clinical background**

1. Embedded Challenge Fall 2026, *SynapSense: A Wrist-Worn System for Seizure Detection and Alerting*, concept design document (course handout).
2. Centers for Disease Control and Prevention (CDC), *Types of Seizures* (May 15, 2024). https://www.cdc.gov/epilepsy/about/types-of-seizures.html
3. Epilepsy Foundation, *Types of Seizures*. https://www.epilepsy.com/what-is-epilepsy/seizure-types
4. International League Against Epilepsy (ILAE), *Updated classification of epileptic seizures: Position paper* (2025). https://pmc.ncbi.nlm.nih.gov/articles/PMC12169392/
5. American Epilepsy Society, Epilepsy Foundation and Danny Did Foundation, *Position Statement on Noninvasive Seizure Detection/Alerting Devices*. https://cms.aesnet.org/about/about-aes/position-statements/noninvasive-seizure-detection-alerting-devices
6. Mohamed et al., *Automated seizure detection using wearable devices: updated systematic review and meta-analysis* (2026). https://pmc.ncbi.nlm.nih.gov/articles/PMC13350324/

**Algorithm parameters**

7. Joo et al. (2017), *Sensors* 17(3):481. https://doi.org/10.3390/s17030481
8. Nijsen (2008), PhD thesis, Eindhoven University of Technology. https://www.sps.tue.nl/rmaarts/RMA_papers/nij08pu1.pdf
9. Freitas et al. (2013), *Epilepsy & Behavior*. https://doi.org/10.1016/j.yebeh.2013.08.010
10. Böttcher et al. (2021), *JMIR mHealth and uHealth* 9(11):e27674. https://mhealth.jmir.org/2021/11/e27674
11. Johansson et al. (2019), *Seizure*. https://doi.org/10.1016/j.seizure.2018.12.024
12. Onorati et al. (2017), *Epilepsia*. https://doi.org/10.1111/epi.13899
13. Velez et al. (2016), *Seizure*. https://doi.org/10.1016/j.seizure.2016.04.009
14. Arends et al. (2018), *Epilepsia*. https://doi.org/10.1111/epi.14053
15. OpenSeizureDetector, *Pebble version seizure detection algorithm*. https://www.openseizuredetector.org.uk/pebble-version-seizure-detection-algorithm/
16. Abstracts only: Theodore et al. (1994); Pan et al. (2016); Kramer et al. (2011); Beniczky et al. (2013); Beniczky et al. (2018); Meritam et al. (2018).
17. CDC, *First Aid for Seizures*. https://www.cdc.gov/epilepsy/first-aid-for-seizures/index.html

**Hardware and software**

18. STMicroelectronics, *LSM6DS3TR-C datasheet*. https://files.seeedstudio.com/wiki/XIAO-BLE/ST_LSM6DS3TR_Datasheet.pdf
19. Seeed Studio, *Getting Started with Seeed Studio XIAO nRF52840 (Sense)*. https://wiki.seeedstudio.com/XIAO_BLE/ and the [schematic](https://files.seeedstudio.com/wiki/XIAO-BLE/Seeed_Studio_XIAO_nRF52840_PDF.pdf)
20. Apple, *Accessory Design Guidelines for Apple Devices* (Bluetooth LE advertising intervals). https://developer.apple.com/accessories/Accessory-Design-Guidelines.pdf
21. Arduino, *ArduinoBLE library*. https://github.com/arduino-libraries/ArduinoBLE
22. Punch Through, *LightBlue*. https://punchthrough.com/lightblue/
23. SmonSE, *Wearable Case for Seeed Xiao (22 mm Strap)*, Printables, licensed CC BY-NC-SA 4.0. https://www.printables.com/model/1429770-wearable-case-for-seeed-xiao-22-mm-strap
