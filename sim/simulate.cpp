// Laptop test for the detector: g++ -O2 -std=c++17 -I../include simulate.cpp ../src/detector.cpp -o sim
// Generates synthetic wrist signals for a tonic-clonic seizure and everyday
// activities, runs the exact detector code on them, and reports alerts.
// Synthetic data only checks the logic. Real thresholds are tuned on the board.

#include <cstdio>
#include <cmath>
#include <random>
#include <vector>
#include <string>
#include <functional>
#include <memory>
#include "detector.h"

static std::mt19937 rng;
static float gauss(float sd) { std::normal_distribution<float> d(0, sd); return d(rng); }
static float uni(float a, float b) { std::uniform_real_distribution<float> d(a, b); return d(rng); }

// A movement segment: fills a sample given time since segment start (s)
struct Segment {
  std::string name;
  float seconds;
  std::function<void(float t, Sample&)> gen;
  bool isSeizure = false;   // clonic phase: an alert here is a true detection
};

static void base(Sample& s, float gx, float gy, float gz) {  // gravity + sensor noise
  s.ax = gx + gauss(0.01f); s.ay = gy + gauss(0.01f); s.az = gz + gauss(0.01f);
  s.gx = gauss(1); s.gy = gauss(1); s.gz = gauss(1);
}

// Rhythmic movement with frequency jitter and amplitude wobble
struct Osc { float phase = 0, f, fJit, amp, ampJit, gyro; float a = 1;
  float step(float dt) {                     // returns a value in [-1, 1]
    phase += 2 * M_PI * (f + gauss(fJit)) * dt;
    if (uni(0, 1) < 0.02f) a = 1 + uni(-ampJit, ampJit);
    return sinf(phase);
  }
};

static Segment rest(float sec) {
  return {"rest", sec, [](float, Sample& s) { base(s, 0, 0.2f, 0.98f); }};
}

static Segment rhythmic(std::string name, float sec, float f, float fJit, float acc,
                        float gyro, float ampJit, bool seizure = false, float fEnd = -1) {
  auto o = std::make_shared<Osc>(); o->f = f; o->fJit = fJit; o->ampJit = ampJit;
  Segment seg{name, sec, nullptr, seizure};
  seg.gen = [o, f, fEnd, sec, acc, gyro](float t, Sample& s) {
    if (fEnd > 0) o->f = f + (fEnd - f) * (t / sec);       // jerks slow down over time
    float v = o->step(1.0f / SAMPLE_RATE_HZ) * o->a;
    float w = cosf(o->phase) * o->a;
    base(s, 0, 0.2f, 0.98f);
    s.ax += acc * v + gauss(0.1f * acc);
    s.ay += 0.6f * acc * w + gauss(0.1f * acc);
    s.az += 0.3f * acc * v + gauss(0.1f * acc);
    s.gx += gyro * w; s.gy += 0.5f * gyro * v; s.gz += 0.3f * gyro * w;
  };
  return seg;
}

// Running: slow 1.4 Hz arm swing plus sharp foot-strike impacts at 2.8 Hz
static Segment running(float sec) {
  return {"running", sec, [](float t, Sample& s) {
    base(s, 0, 0.2f, 0.98f);
    float sw = sinf(2 * M_PI * 1.4f * t);
    float ph = fmodf(t * 2.8f, 1.0f);
    float impact = ph < 0.06f ? 1.5f * sinf(M_PI * ph / 0.06f) : 0;
    s.ax += 1.0f * sw + gauss(0.1f); s.ay += impact + gauss(0.1f); s.az += 0.4f * sw;
    s.gx += 250 * cosf(2 * M_PI * 1.4f * t); s.gy += gauss(20);
  }};
}

// Brushing teeth: ~4.5 Hz scrubbing, moderate, with pauses to switch side
static Segment brushing(float sec) {
  auto o = std::make_shared<Osc>(); o->f = 4.5f; o->fJit = 0.8f; o->ampJit = 0.4f;
  return {"brushing teeth", sec, [o](float t, Sample& s) {
    base(s, 0.5f, 0.6f, 0.6f);
    if (fmodf(t, 12.0f) > 10.0f) return;      // 2 s pause every 12 s
    float v = o->step(1.0f / SAMPLE_RATE_HZ) * o->a;
    s.ax += 0.45f * v + gauss(0.08f); s.ay += 0.15f * v; s.gx += 90 * cosf(o->phase) * o->a;
  }};
}

// Clapping: sharp impacts ~3 Hz
static Segment clapping(float sec) {
  return {"clapping", sec, [](float t, Sample& s) {
    base(s, 0, 0.2f, 0.98f);
    float ph = fmodf(t * 3.0f, 1.0f);
    s.ax += ph < 0.05f ? 3.0f : 0.3f * sinf(2 * M_PI * 3 * t);
    s.gx += 100 * sinf(2 * M_PI * 3 * t);
  }};
}

// Fall: one hard impact, a tumble, then lying still
static Segment fall(float sec) {
  return {"fall + lying still", sec, [](float t, Sample& s) {
    base(s, 0.98f, 0, 0.2f);
    if (t > 1.0f && t < 1.1f) { s.ax += 6; s.ay += 3; s.gx += 400; }
    else if (t > 0.5f && t < 1.0f) { s.ax += gauss(1); s.gz += 300; }
  }};
}

// Tonic phase: stiffening = little movement, fine fast tremor, posture change
static Segment tonic(float sec) {
  return {"tonic (stiffening)", sec, [](float t, Sample& s) {
    base(s, 0.4f, 0.4f, 0.8f);
    s.ax += 0.06f * sinf(2 * M_PI * 10 * t); s.gx += 15 * sinf(2 * M_PI * 10 * t);
  }};
}

struct Scenario { std::string name; std::vector<Segment> segs; };

struct Outcome { bool alerted = false; float alertAt = -1; float seizureStart = -1;
                 bool falseAlarm = false; int maxScore = 0; };

static Outcome run(const Scenario& sc, bool verbose) {
  SampleBuffer<BUFFER_SIZE> buf;
  detectorReset();
  Outcome out;
  uint32_t ms = 0; int sinceHop = 0;
  for (auto& seg : sc.segs) {
    float segStart = ms / 1000.0f;
    if (seg.isSeizure && out.seizureStart < 0) out.seizureStart = segStart;
    int n = (int)(seg.seconds * SAMPLE_RATE_HZ);
    for (int i = 0; i < n; i++) {
      Sample s; s.t_ms = ms; seg.gen(i / (float)SAMPLE_RATE_HZ, s);
      buf.push(s); ms += SAMPLE_PERIOD_MS;
      if (++sinceHop >= HOP_SAMPLES && buf.size() >= ANALYSIS_SAMPLES) {
        sinceHop = 0;
        DetResult r = detectorStep(buf, ms);
        if (r.score > out.maxScore) out.maxScore = r.score;
        if (verbose)
          printf("  t=%5.1fs %-20s acc=%.2fg gyro=%4.0f f=%4.1fHz rhythm=%.2f %s score=%2d %s\n",
                 ms / 1000.0f, seg.name.c_str(), r.f.accRms, r.f.gyroRms, r.f.freqHz,
                 r.f.rhythm, r.candidate ? "C" : " ", r.score,
                 r.newAlert ? "<<< ALERT" : "");
        if (r.newAlert) {
          if (!out.alerted) { out.alerted = true; out.alertAt = ms / 1000.0f; }
          if (!seg.isSeizure) out.falseAlarm = true;
        }
      }
    }
  }
  return out;
}

int main(int argc, char** argv) {
  bool verbose = argc > 1;
  std::vector<std::function<Scenario()>> makers = {
    [] { return Scenario{"Tonic-clonic seizure", {rest(20), tonic(15),
          rhythmic("clonic (jerking)", 60, 5.0f, 0.3f, 1.3f, 300, 0.35f, true, 3.0f), rest(60)}}; },
    [] { return Scenario{"Weaker seizure", {rest(20), tonic(10),
          rhythmic("clonic (jerking)", 45, 4.5f, 0.3f, 0.8f, 170, 0.35f, true, 3.0f), rest(40)}}; },
    [] { return Scenario{"Very brief jerking (8 s)", {rest(20),
          rhythmic("brief jerks", 8, 5.0f, 0.3f, 1.3f, 300, 0.3f), rest(30)}}; },
    [] { return Scenario{"Resting", {rest(180)}}; },
    [] { return Scenario{"Walking", {rest(10),
          rhythmic("walking", 180, 1.8f, 0.1f, 0.35f, 90, 0.2f), rest(10)}}; },
    [] { return Scenario{"Running", {rest(10), running(180), rest(10)}}; },
    [] { return Scenario{"Brushing teeth (2 min)", {rest(10), brushing(120), rest(10)}}; },
    [] { return Scenario{"Waving hello (6 s)", {rest(20),
          rhythmic("waving", 6, 3.0f, 0.2f, 1.2f, 250, 0.2f), rest(20)}}; },
    [] { return Scenario{"Clapping (15 s)", {rest(20), clapping(15), rest(20)}}; },
    [] { return Scenario{"Fall", {rest(20), fall(30)}}; },
    [] { return Scenario{"Vigorous shaking (8 s, e.g. drying hands)", {rest(20),
          rhythmic("shaking", 8, 5.0f, 0.3f, 2.0f, 350, 0.2f), rest(20)}}; },
    [] { return Scenario{"Vigorous shaking (20 s, e.g. cocktail)", {rest(20),
          rhythmic("shaking", 20, 5.0f, 0.3f, 2.0f, 350, 0.2f), rest(20)}}; },
  };

  const int TRIALS = 20;
  printf("%-42s %8s %14s %9s\n", "Scenario (20 random trials each)", "alerts", "time-to-alert", "maxScore");
  for (size_t k = 0; k < makers.size(); k++) {
    int alerts = 0; float lat = 0; int latN = 0; int maxS = 0;
    std::string name;
    for (int trial = 0; trial < TRIALS; trial++) {
      rng.seed(1000 * k + trial);
      Scenario sc = makers[k]();
      name = sc.name;
      bool v = verbose && trial == 0 && std::string(argv[1]) == std::to_string(k);
      if (v) printf("\n--- %s ---\n", name.c_str());
      Outcome o = run(sc, v);
      if (o.alerted) { alerts++; if (o.seizureStart >= 0) { lat += o.alertAt - o.seizureStart; latN++; } }
      if (o.maxScore > maxS) maxS = o.maxScore;
    }
    char latStr[32] = "-";
    if (latN) snprintf(latStr, sizeof latStr, "%.1f s", lat / latN);
    printf("%-42s %5d/%-2d %14s %9d\n", name.c_str(), alerts, TRIALS, latStr, maxS);
  }
}
