#include <math.h>
#include "detector.h"

// ---------------- Stage 1: features of one window ----------------

// Lags (in samples) that match 3-8 Hz at 50 Hz: 50/8 = 6.25 -> 7, 50/3 = 16.7 -> 16
static const int LAG_MIN = (int)ceilf(SAMPLE_RATE_HZ / FREQ_MAX_HZ);
static const int LAG_MAX = (int)floorf(SAMPLE_RATE_HZ / FREQ_MIN_HZ);

// Working copy of the window with the mean removed (gravity + posture gone).
// Static so it is not on the stack: 3 x 200 floats = 2.4 KB.
static float ax[ANALYSIS_SAMPLES], ay[ANALYSIS_SAMPLES], az[ANALYSIS_SAMPLES];

// Normalised autocorrelation of the 3-axis acceleration at one lag.
// Using all 3 axes together makes it work in any wrist orientation.
static float autocorr(int lag) {
  const int n = ANALYSIS_SAMPLES - lag;
  float num = 0, e1 = 0, e2 = 0;
  for (int t = 0; t < n; t++) {
    num += ax[t] * ax[t + lag] + ay[t] * ay[t + lag] + az[t] * az[t + lag];
    e1  += ax[t] * ax[t] + ay[t] * ay[t] + az[t] * az[t];
    e2  += ax[t + lag] * ax[t + lag] + ay[t + lag] * ay[t + lag] + az[t + lag] * az[t + lag];
  }
  if (e1 <= 0 || e2 <= 0) return 0;
  return num / sqrtf(e1 * e2);
}

Features computeFeatures(const SampleBuffer<BUFFER_SIZE>& buf) {
  Features f = {0, 0, 0, 0, false, false};
  const int n = ANALYSIS_SAMPLES;
  const int start = buf.size() - n;

  // Means, gyro energy, saturation
  float mx = 0, my = 0, mz = 0, gyroSq = 0;
  for (int i = 0; i < n; i++) {
    const Sample& s = buf.at(start + i);
    mx += s.ax; my += s.ay; mz += s.az;
    gyroSq += s.gx * s.gx + s.gy * s.gy + s.gz * s.gz;
    if (fabsf(s.ax) > ACC_SAT_G || fabsf(s.ay) > ACC_SAT_G || fabsf(s.az) > ACC_SAT_G)
      f.saturated = true;
  }
  mx /= n; my /= n; mz /= n;
  f.gyroRms = sqrtf(gyroSq / n);

  // Remove the mean and measure movement strength
  float vx = 0, vy = 0, vz = 0;
  for (int i = 0; i < n; i++) {
    const Sample& s = buf.at(start + i);
    ax[i] = s.ax - mx; ay[i] = s.ay - my; az[i] = s.az - mz;
    vx += ax[i] * ax[i]; vy += ay[i] * ay[i]; vz += az[i] * az[i];
  }
  vx /= n; vy /= n; vz /= n;
  f.accRms = sqrtf(vx + vy + vz);
  f.stuck  = (vx < STUCK_VAR && vy < STUCK_VAR && vz < STUCK_VAR);

  // Rhythm: highest autocorrelation PEAK in the 3-8 Hz lag range.
  // It must be a real peak (higher than both neighbours), otherwise a slow
  // rhythm like running (~1.4 Hz) would leak in at the edge of the range.
  float prev = autocorr(LAG_MIN - 1);
  float cur  = autocorr(LAG_MIN);
  for (int lag = LAG_MIN; lag <= LAG_MAX; lag++) {
    float next = autocorr(lag + 1);
    if (cur > prev && cur >= next && cur > f.rhythm) {
      f.rhythm = cur;
      f.freqHz = (float)SAMPLE_RATE_HZ / lag;
    }
    prev = cur; cur = next;
  }
  return f;
}

static bool isCandidate(const Features& f) {
  return f.accRms  >= ACC_RMS_MIN &&
         f.gyroRms >= GYRO_RMS_MIN &&
         f.rhythm  >= RHYTHM_MIN &&
         f.freqHz  >= FREQ_MIN_HZ && f.freqHz <= FREQ_MAX_HZ;
}

// 0..1: how far past each threshold this window is
static float strength(const Features& f) {
  auto clamp01 = [](float v) { return v < 0 ? 0 : (v > 1 ? 1 : v); };
  float a = clamp01(f.accRms / ACC_RMS_MIN - 1);
  float g = clamp01(f.gyroRms / GYRO_RMS_MIN - 1);
  float r = clamp01((f.rhythm - RHYTHM_MIN) / (1 - RHYTHM_MIN));
  return (a + g + r) / 3;
}

// ---------------- Stage 2: persistence and alert logic ----------------

static int      score = 0;
static bool     inAlert = false;
static uint32_t alertStartMs = 0;
static uint32_t cooldownUntilMs = 0;
static float    strengthSum = 0;   // averaged into the event confidence
static int      strengthCount = 0;

void detectorReset() {
  score = 0; inAlert = false; alertStartMs = 0; cooldownUntilMs = 0;
  strengthSum = 0; strengthCount = 0;
}

DetResult detectorStep(const SampleBuffer<BUFFER_SIZE>& buf, uint32_t nowMs) {
  DetResult r;
  r.f = computeFeatures(buf);
  r.candidate = isCandidate(r.f);
  r.newAlert = false;

  // Persistence score: rises 1 per seizure-like second, falls 2 per normal second.
  // One odd window does not reset it, but a few normal ones do.
  if (r.candidate) {
    score = score + 1 > SCORE_MAX ? SCORE_MAX : score + 1;
    strengthSum += strength(r.f); strengthCount++;
  } else {
    score = score - SCORE_DECAY < 0 ? 0 : score - SCORE_DECAY;
    if (score == 0 && !inAlert) { strengthSum = 0; strengthCount = 0; }
  }

  // Raise the alert once per event (cooldown stops repeats)
  if (!inAlert && score >= SCORE_ALERT && nowMs >= cooldownUntilMs) {
    inAlert = true;
    alertStartMs = nowMs;
    r.newAlert = true;
  }

  // End the alert when movement has settled and the minimum time has passed
  if (inAlert && score == 0 && nowMs - alertStartMs >= ALERT_MIN_MS) {
    inAlert = false;
    cooldownUntilMs = nowMs + COOLDOWN_MS;
    strengthSum = 0; strengthCount = 0;
  }

  r.score = score;
  float avg = strengthCount ? strengthSum / strengthCount : 0;
  r.confidence = (uint8_t)(50 + 50 * avg);   // 50 = just past thresholds, 100 = far past

  if (r.f.stuck)                      r.state = DetState::Fault;
  else if (inAlert)                   r.state = DetState::Alert;
  else if (score >= SCORE_CANDIDATE)  r.state = DetState::Candidate;
  else                                r.state = DetState::Normal;
  return r;
}
