#pragma once
// SynapSense - shared settings

// ---- Sampling ----
constexpr int SAMPLE_RATE_HZ   = 50;                       // IMU samples per second
constexpr int SAMPLE_PERIOD_MS = 1000 / SAMPLE_RATE_HZ;    // 20 ms
constexpr int WINDOW_SECONDS   = 5;                        // data kept on the board
constexpr int BUFFER_SIZE      = SAMPLE_RATE_HZ * WINDOW_SECONDS;  // 250 samples

// ---- Debug ----
constexpr bool USE_FAKE_IMU    = false;  // true = test without the sensor (r/w/s commands)
constexpr int  STATUS_PRINT_MS = 1000;   // serial status line every second

// ---- Detector: analysis windows ----
constexpr int ANALYSIS_SECONDS = 4;                                 // each window looks at 4 s
constexpr int ANALYSIS_SAMPLES = SAMPLE_RATE_HZ * ANALYSIS_SECONDS; // 200 samples
constexpr int HOP_SAMPLES      = SAMPLE_RATE_HZ;                    // new window every 1 s (75% overlap)

// ---- Detector: stage 1 (is this window seizure-like?) ----
// Tune these on Saturday with real data from the serial monitor.
constexpr float ACC_RMS_MIN   = 0.60f;  // g, movement strength (gravity removed)
constexpr float GYRO_RMS_MIN  = 120.0f; // deg/s, wrist rotation strength
constexpr float RHYTHM_MIN    = 0.50f;  // 0..1, how periodic the shaking is
constexpr float FREQ_MIN_HZ   = 3.0f;   // clonic jerking band
constexpr float FREQ_MAX_HZ   = 8.0f;

// ---- Detector: stage 2 (does it persist?) ----
// Score +1 for each seizure-like window, -2 for each normal one.
constexpr int SCORE_CANDIDATE = 3;      // ~3 s  -> blue LED "checking"
constexpr int SCORE_ALERT     = 15;     // ~15 s -> alert
constexpr int SCORE_DECAY     = 2;
constexpr int SCORE_MAX       = 25;
constexpr uint32_t ALERT_MIN_MS = 60000; // alert LED stays on at least 60 s
constexpr uint32_t COOLDOWN_MS  = 60000; // no second alert within 60 s of an event ending

// ---- Sensor quality ----
constexpr float ACC_SAT_G     = 15.5f;  // near the +-16 g limit = clipped
constexpr float STUCK_VAR     = 1e-7f;  // a live sensor always has some noise

// ---- Bluetooth ----
constexpr int  BLE_STATUS_MS   = 10000;  // status update to the phone every 10 s

// ---- Battery ----
constexpr uint32_t BATT_PERIOD_MS    = 60000;   // read the battery once a minute
constexpr float    VBAT_DIVIDER      = 2.961f;  // board divider (1M + 510k) / 510k
constexpr float    ADC_FULL_SCALE_MV = 3300.0f; // nRF52 ADC full scale
constexpr int      VBAT_PLAUSIBLE_MV = 2500;    // below this = no battery attached
constexpr int      VBAT_LOW_MV       = 3500;    // low battery warning
