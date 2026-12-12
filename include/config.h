// [SynapSense Configuration]
// threshold / timing / window / gate / score / ble / led / ...

#pragma once

#include <stddef.h>
#include <stdint.h>

namespace cfg {

// ============================================================ IMU

constexpr float    SAMPLE_RATE_HZ      = 52.0f;      // 〔SPEC〕
constexpr float    ACCEL_G_PER_LSB     = 0.000244f;  // 〔SPEC〕±8 g value range
constexpr float    GYRO_DPS_PER_LSB    = 0.070f;     // 〔SPEC〕±2000 dps value range
constexpr uint16_t FIFO_BATCH_SETS     = 52;         // 〔DEF〕FIFO read batch sets-> INT1 trigger
constexpr uint16_t FIFO_MAX_READ_SETS  = 128;        // 〔DEF〕FIFO max read batch sets (during main loop stall, FIFO may have more than one batch)
constexpr int16_t  CLIP_RAW_LIMIT      = 32000;      // 〔DEF〕raw value limit -> clip
constexpr uint16_t CLIP_SETS_FOR_FAULT = 3;          // 〔EST〕batch reaching full capacity means -> [FAIL] IMU fault
constexpr uint32_t IMU_POLL_TIMEOUT_MS = 1500;       // 〔DEF〕IMU poll timeout -> poll FIFO
constexpr uint32_t IMU_STALL_MS        = 3000;       // 〔DEF〕IMU stall timeout -> IMU no response
constexpr uint32_t IMU_RETRY_MS        = 5000;       // 〔DEF〕IMU no response -> retry

// ============================================================ Window

constexpr size_t WINDOW_SAMPLES = 208;   // 〔DEF〕analysis window ≈ 4s, within the 2–5s suggested by the course document
constexpr size_t HOP_SAMPLES    = 52;    // 〔DEF〕window gap ≈ 1s, aligned with FIFO batch (adjacent windows overlap ≈ 3s)
constexpr size_t BUFFER_SAMPLES = 1664;  // 〔DEF〕circular buffer ≈ 32s, the length of event snapshot (≈ 20 kB)
constexpr size_t FFT_SIZE       = 256;   // 〔DEF〕FFT size = 2^8, 208 samples padded to 2^8

// ============================================================ Candidate Gate
// A window passes the gate only if all three intensity features reach these values; only then is dom_freq
// computed and the window scored. Each value is the smallest motion we still want to look at: a 3.5 Hz
// shake with 0.1 g RMS (Johansson 2019) and ±1° of rotation. 3.5 Hz is an early, literature-based
// compromise: Joo 2017 puts seizure power in 4–8 Hz, and 3.5 Hz leaves a 0.5 Hz margin below 4 Hz.
// At the same amplitude a slower shake gives smaller var_rate and gyro_rms, so the lowest frequency
// gives the lowest thresholds. Retune all three with recorded data.
// For a sine of frequency f, acceleration amplitude A and rotation amplitude Θ:
//   acc_rms  = A / √2
//   var_rate = mean |da/dt| = 4 A f = 4√2 f acc_rms ≈ 5.66 f acc_rms  ->  5.66 × 3.5 × 0.1 ≈ 1.98 g/s
//   gyro_rms = RMS of 2π f Θ cos(2π f t) = √2 π f Θ ≈ 4.44 f Θ         ->  4.44 × 3.5 × 1   ≈ 15.5 dps
// The same values are the LO ends of the feature scores below: a window that just passes the gate
// scores 0 there, and the score rises with stronger motion.
constexpr float GATE_ACC_RMS_G    = 0.10f;  // 〔REF〕Johansson 2019 motion threshold
constexpr float GATE_VAR_RATE_GPS = 2.0f;   // 〔DERIV〕0.1 g RMS, 3.5 Hz sine: 5.66 × 3.5 × 0.1 ≈ 1.98 g/s
constexpr float GATE_GYRO_RMS_DPS = 15.0f;  // 〔DERIV〕±1°, 3.5 Hz reciprocating motion: 4.44 × 3.5 × 1 ≈ 15.5 dps; ±1°〔EST〕

// ============================================================ Window Score
// Only windows that passed the gate are scored; the others score 0.
//   feature score   r(x) = clamp((x - LO) / (HI - LO), 0, 1)
//   strength score  S_I  = 0.40 r(acc_rms) + 0.30 r(var_rate) + 0.30 r(gyro_rms)
//   rhythm score    S_R  = trapezoid(dom_freq), 0..1
//   window score    S    = sqrt(S_I × S_R); the window is a hit when S >= S_POS
// S is a geometric mean, so it needs both parts: strong motion at the wrong frequency, or the right
// frequency with weak motion, scores low. Example: S_I = 0.5 and S_R = 1 give S = 0.71.

// each feature score: below LO -> 0, above HI -> 1, linear in between
constexpr float ACC_RMS_LO_G      = 0.10f;  // 〔REF〕using gate threshold value as low limit (Johansson 2019 motion threshold)
constexpr float ACC_RMS_HI_G      = 0.40f;  // 〔EST〕
constexpr float VAR_RATE_LO_GPS   = 2.0f;   // 〔DERIV〕using gate threshold value as low limit
constexpr float VAR_RATE_HI_GPS   = 8.0f;   // 〔DERIV〕0.4 g RMS, 3.5 Hz
constexpr float GYRO_RMS_LO_DPS   = 15.0f;  // 〔DERIV〕using gate threshold value as low limit
constexpr float GYRO_RMS_HI_DPS   = 80.0f;  // 〔DERIV〕±5°, 3.5 Hz -> 77.7 -> round to 80; ±5°〔EST〕

// Strength score = weighted average of three features, sum of weights is 1
constexpr float WEIGHT_ACC_RMS  = 0.40f;  // 〔DEF〕
constexpr float WEIGHT_VAR_RATE = 0.30f;  // 〔DEF〕
constexpr float WEIGHT_GYRO_RMS = 0.30f;  // 〔DEF〕

// Rhythm score = trapezoidal score of dominant frequency: below ZERO_LO -> 0, between FULL_LO and FULL_HI -> 1, above ZERO_HI -> 0, linear in between
constexpr float DOM_FREQ_ZERO_LO_HZ = 3.5f;   // 〔EST〕leave 0.5 Hz margin for 4 Hz threshold, avoid jumping back and forth around 4 Hz
constexpr float DOM_FREQ_FULL_LO_HZ = 4.0f;   // 〔REF〕Joo 2017: power most concentrated in 4–8 Hz
constexpr float DOM_FREQ_FULL_HI_HZ = 8.0f;   // 〔REF〕Joo 2017: OpenSeizureDetector uses 3–8 Hz
constexpr float DOM_FREQ_ZERO_HI_HZ = 10.0f;  // 〔EST〕
// 〔MEAS〕Field test 2026-12-06, watch on the moving wrist during daily activities. dom_freq of the windows
// that passed the gate, p50 / p90 / max:
//   treadmill jog, 3.5 mph       2.50 / 2.60 / 2.61 Hz
//   daily activity and walking   0.83–0.94 / 1.66–1.83 / 1.91 Hz  (two segments)
//   tooth brushing               2.50 / 3.26 / 4.24 Hz
//   drumming                     4.71 / 5.69 / 6.10 Hz
// Everyday motion stays below DOM_FREQ_ZERO_LO_HZ, so its rhythm score is 0; only a few brushing windows
// reached 4 Hz. Drumming is strong rhythm inside 4–8 Hz, the same signature as clonic jerks, so it raises
// a pre-alert by design (cancel with the button). The trapezoid is kept unchanged.

// Dominant frequency search range
constexpr float DOM_SEARCH_LO_HZ = 0.5f;   // 〔EST〕avoid residual gravity and attitude changes
constexpr float DOM_SEARCH_HI_HZ = 12.0f;  // 〔DEF〕within accelerometer bandwidth (≈ 13 Hz)

// Threshold S_POS: window score reaches it to be a valid window; during cooldown period, adjust S_POS within limits
// Adaptation, once per event when cooldown starts:
//   cancelled with the button                           -> S_POS += S_POS_STEP  (false alarm: be stricter)
//   alarm whose hit windows averaged < S_POS + MARGIN   -> S_POS -= S_POS_STEP  (barely triggered: be looser)
//   the result is clamped to [S_POS_MIN, S_POS_MAX] and saved in Flash together with the templates (see Storage)
constexpr float S_POS_INITIAL = 0.55f;  // 〔EST〕value before anything has been learned
constexpr float S_POS_MIN     = 0.45f;  // 〔EST〕adaptation never goes below this
constexpr float S_POS_MAX     = 0.70f;  // 〔EST〕adaptation never goes above this
constexpr float S_POS_STEP    = 0.02f;  // 〔EST〕max adjustment per event
constexpr float S_POS_MARGIN  = 0.10f;  // 〔EST〕alarm event average score is not much higher than S_POS, then adjust S_POS down
// 〔MEAS〕Field test 2026-12-06: in every daily activity at least 90 % of the gated windows scored S = 0
// (p90 = 0). The highest windows were brushing 0.94 and drumming 1.00, both above S_POS_MAX, so another
// S_POS within its limits would not have changed which of them were hits; S_POS_INITIAL is kept. What kept
// brushing from a pre-alert was persistence: its hits were too rare to reach N_TRIGGER of the last 10.

// ============================================================ Duration and Reset
// Each window gets two marks, remembered for the last HISTORY_LEN windows:
//   hit      S >= S_POS: strong and rhythmic at 4–8 Hz
//   ongoing  gate passed and dom_freq >= RESET_FREQ_HZ: still moving rhythmically, at any rate above 1 Hz
// Trigger: hits >= N_TRIGGER (7 of the last 10) -> PRE-alert; 6 or 9 when a template matches (see Template).
// Reset:   in ALARM, ongoing <= N_RESET (2 of the last 10) -> the event is over and cooldown starts.
// Hysteresis: triggering needs strong 4–8 Hz windows, staying in alarm only needs motion above 1 Hz,
// so a convulsion that slows down keeps the alarm on until it has almost stopped.
// Trigger mechanism:
constexpr uint8_t HISTORY_LEN       = 10;    // 〔DEF〕remember last 10 windows, 10s
constexpr uint8_t N_TRIGGER         = 7;     // 〔REF〕Velez 2016: shake >= 7s to trigger
constexpr uint8_t N_TRIGGER_RELAXED = 6;     // 〔EST〕decrease threshold (7 to 6) when current action is similar to previous alarm template
constexpr uint8_t N_TRIGGER_STRICT  = 9;     // 〔EST〕increase threshold (7 to 9) when current action is similar to previous cancelled template

// Reset mechanism:
constexpr uint8_t N_RESET           = 2;     // 〔DEF〕alarm -> "still shaking" window at or below this number is considered reset
constexpr float   RESET_FREQ_HZ     = 1.0f;  // 〔REF〕Nijsen: spasm slows down to 0.33–1 Hz; below it is not considered still shaking

// ============================================================ Timing

constexpr uint32_t CANCEL_WINDOW_MS     = 5000;    // 〔DEF〕time length of window for canceling the alarm
constexpr uint32_t COOLDOWN_MS          = 120000;  // 〔REF〕Johansson 2019: cooldown period after detection
// A cancel means the wearer could respond, so monitoring resumes soon. The negative template and S_POS are
// updated at the moment of the cancel, so this length does not limit learning.
constexpr uint32_t CANCEL_COOLDOWN_MS   = 5000;    // 〔DEF〕cooldown after a cancel, used instead of COOLDOWN_MS
constexpr uint32_t ALARM_MAX_MS         = 120000;  // 〔REF〕maximum alarm duration; whole convulsion lasts 62–75 s on average (Theodore 1994, Böttcher 2021)
constexpr uint32_t SELF_CHECK_PERIOD_MS = 30000;   // 〔DEF〕self-check period for battery and device status during non-alarm period

// ============================================================ Template
// When an event ends, the mean template vector of its hit windows (acc_rms, var_rate, gyro_rms, dom_freq,
// each scaled to 0..1) is learned: an alarm that was not cancelled becomes a positive template, a cancelled
// one a negative template. similarity = 1 - RMS difference of two template vectors (1 = identical).
// Templates never change the gate; while a new candidate is being confirmed, its best similarity to
// each kind of template changes how many hits are needed and the confidence:
//   below 0.85     no effect
//   0.85 to 0.95   confidence correction grows linearly: up to +15 (positive) or -30 (negative)
//   0.95 and up    full correction, and the trigger needs 6 hits (positive) or 9 (negative) instead of 7
// When learning, a vector >= 0.90 similar to a stored template of the same kind is merged into it
// (count-weighted average); otherwise it fills a free slot or replaces the least used template.
// The templates are saved in Flash after every review and restored at power-on (see Storage).

constexpr uint8_t TEMPLATE_SLOTS      = 3;      // 〔DEF〕positive and negative templates each retain 3 (top-3)

constexpr float   TEMPLATE_MERGE_SIM  = 0.90f;  // 〔DEF〕similarity to existing templates reaches it to merge, otherwise create or replace
constexpr float   TEMPLATE_MATCH_SIM  = 0.95f;  // 〔DEF〕similarity reaches it to loosen or tighten the trigger threshold
constexpr float   SIM_RAMP_START      = 0.85f;  // 〔DEF〕confidence correction starts from this similarity
constexpr float   SIM_RAMP_WIDTH      = 0.10f;  // 〔DEF〕confidence correction is full at SIM_RAMP_START + SIM_RAMP_WIDTH = 0.95

constexpr float   CONF_BONUS_MAX      = 15.0f;  // 〔DEF〕full confidence bonus (points) for a positive match
constexpr float   CONF_PENALTY_MAX    = 30.0f;  // 〔DEF〕full confidence penalty (points) for a negative match

// ============================================================ Battery

constexpr float   BATTERY_LOW_V       = 3.5f;                // 〔DEF〕below it reports [BATTERY] LOW, also the voltage corresponding to 0%
constexpr float   BATTERY_FULL_V      = 4.2f;                // 〔SPEC〕charging chip BQ25101 cutoff voltage, set to 100%
constexpr float   BATTERY_DIVIDER     = 1510.0f / 510.0f;    // 〔SPEC〕1 MΩ and 510 kΩ voltage divider
constexpr float   ADC_REFERENCE_V     = 2.4f;                // 〔DEF〕internal 2.4 V reference
constexpr float   ADC_FULL_SCALE      = 4096.0f;             // 〔DEF〕12-bit ADC
constexpr float   BATTERY_CALIBRATION = 1.022f;              // 〔MEAS〕multimeter 4.15 V while the board reported 80 % (= 4.06 V): 4.15 / 4.06
constexpr uint8_t BATTERY_ADC_SAMPLES = 8;                   // 〔DEF〕read 8 times and average

// ============================================================ LED & Button

constexpr uint32_t LED_TICK_MS          = 100;  // 〔DEF〕LED timer period
constexpr uint8_t  LED_FAST_HALF_TICKS  = 1;    // 〔DEF〕fast blink: on 100 ms, off 100 ms, 5 times per second
constexpr uint8_t  LED_SLOW_HALF_TICKS  = 5;    // 〔DEF〕slow blink: on 500 ms, off 500 ms, 1 time per second
constexpr uint32_t BUTTON_DEBOUNCE_MS   = 30;   // 〔DEF〕wait for this long to confirm the button press, filter out contact bounce

// ============================================================ BLE

constexpr const char* BLE_DEVICE_NAME  = "SynapSense"; // 〔SPEC〕device name
constexpr const char* BLE_SERVICE_UUID = "5f680001-514a-45d8-a893-73fcf61742a4";  // 〔DEF〕randomly generated for this project
constexpr const char* BLE_MESSAGE_UUID = "5f680002-514a-45d8-a893-73fcf61742a4";
constexpr uint16_t    BLE_ADV_INTERVAL = 32;   // 〔SPEC〕0.625 ms unit, 32 -> 20 ms, Apple's fastest recommended interval
// A notification carries at most MTU - 3 bytes. Phones negotiate a larger MTU when they connect (Mac measured
// 247); a phone that keeps the default MTU of 23 would get only the first 20 bytes, cutting the instruction.
constexpr size_t      MESSAGE_MAX_LEN  = 31;   // 〔DERIV〕longest message "[PRE] CONF: 100 Cancel if False"
constexpr uint16_t    ALARM_COUNT_MAX  = 99;   // 〔DEF〕two digits: "[ALARM] 99 CONF: 100 Call 911" is 29 bytes
constexpr uint16_t    ELAPSED_MAX_S    = 9999; // 〔DEF〕message seconds limit

// ============================================================ Storage
// What the classifier has learned (S_POS and the templates, ≈ 200 bytes) is kept in one 4 kB page of the
// nRF52840's internal Flash, written once after every review and read once at power-on.
// Flash map of the board (1 MB, 4 kB pages):
//   0x00000–0x27000  MBR and SoftDevice area
//   0x27000–0xED000  application firmware (this project uses ≈ 340 kB of it)
//   0xED000–0xF4000  application data; the bootloader does not erase it when new firmware is flashed
//   0xF4000–         UF2 bootloader and its settings
constexpr uint32_t STORAGE_ADDRESS   = 0xF3000;  // 〔SPEC〕last page of the application data area
constexpr uint32_t STORAGE_PAGE_SIZE = 4096;     // 〔SPEC〕nRF52840 Flash page (erase unit)
constexpr uint16_t STORAGE_VERSION   = 1;        // 〔DEF〕record format; a different value discards the saved state at the next start

// ============================================================ Debug

// constexpr uint32_t SERIAL_BAUD         = 115200;
// constexpr bool     DEBUG_PRINT_WINDOWS = true;  // 〔DEF〕print one line per second of features (used to test thresholds)
// constexpr uint8_t  DEBUG_HEADER_EVERY  = 20;    // 〔DEF〕print header every 20 lines

}  // namespace cfg
