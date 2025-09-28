/*
  CubeCell + MaxBotix — Non-blocking, 10s calibration (pos-outlier filtered),
  baseline + 100 mm leniency, adaptive read rate (0.5s/1.0s).

  RULE:
    Count consecutive NEW negative extremes that meet the prune requirement
    (z < 0 && |z| > Z_PRUNE) and are discarded. After 5 in a row, the NEXT
    new negative extreme is forced into the window (accepted) and we
    recalculate its z. Then the streak resets to 0.

  Example logs:
    discarded_new_neg (streak=1)
    ...
    discarded_new_neg (streak=5)
    accept_due_to_neg_discard_streak_and_recalc: value=..., z_before=..., recalculated_z=...
    protect_one_neg_extreme=1
*/

#include "Arduino.h"
#include "LoRaWan_APP.h"
#include <math.h>

// ========= CONFIG =========
#define USE_TRIGGER     0
#define TRIGGER_PIN     GPIO5

// Rolling window
static const uint8_t  W            = 5;
static const float    Z_EPS        = 1e-4f; // higher epsilon to tame tiny sd

// Calibration
static const unsigned CALIB_DURATION_MS = 10000; // 10 s
static const uint16_t MAX_CAL_SAMPLES   = 600;
static const float    Z_CAL_POS_MAX     = 3.0f;  // drop positive outliers during cal
static const uint8_t  CAL_MAX_PASSES    = 5;
static const uint8_t  CAL_MIN_KEEP      = 10;

// Baseline leniency
static const int      LENIENCY_MM       = 100;   // baseline + 100 mm threshold

// Adaptive read periods (post-cal)
static const unsigned RUN_BASE_MS       = 1000;  // slowest: 1.0 s
static const unsigned RUN_FAST_MS       = 500;   // fastest: 0.5 s
static const float    Z_NEG_FAST        = -2.5f; // go fast if newest z <= -2.5

// Pruning threshold for window items (both + and -)
static const float    Z_PRUNE           = 6.0f;  // extreme threshold

// ========= POWER =========
static inline void vextOn()  { pinMode(Vext, OUTPUT); digitalWrite(Vext, LOW); }
static inline void vextOff() { pinMode(Vext, OUTPUT); digitalWrite(Vext, HIGH); }

// ========= ROLLING WINDOW (shift array) =========
static int     win[W];
static uint8_t n = 0; // current count (<= W)

static void push_shift_append(int v) {
  if (n < W) win[n++] = v;
  else {
    for (uint8_t i = 1; i < W; ++i) win[i-1] = win[i];
    win[W-1] = v;
  }
}

static void mean_std(const int *arr, uint16_t cnt, float &mu, float &sd) {
  if (cnt == 0) { mu = 0; sd = 0; return; }
  long long sum = 0; for (uint16_t i=0;i<cnt;++i) sum += arr[i];
  mu = (float)sum / cnt;
  if (cnt == 1) { sd = 0; return; }
  double var = 0.0;
  for (uint16_t i=0;i<cnt;++i) { double d = arr[i] - mu; var += d*d; }
  sd = sqrt(var / cnt);  // population std
}

// ========= PRUNER (for existing items) =========
// This prunes existing window items with |z| > Z_PRUNE.
// It does NOT affect the "discard streak" (that counts NEW discards only).
static uint8_t protect_one_neg_extreme = 0;

static void prune_window_extremes_verbose() {
  for (;;) {
    if (n < 2) return;
    float mu=0, sd=0; mean_std(win, n, mu, sd);
    if (sd < Z_EPS) return;

    int removeIdx = -1;
    float removeZ = 0.0f;
    for (uint8_t i=0; i<n; ++i) {
      float z = (win[i] - mu) / sd;
      if (fabsf(z) > Z_PRUNE) {
        if (z < 0 && protect_one_neg_extreme) {
          protect_one_neg_extreme = 0;               // one-time protection
          Serial.println("prune_skip_once_for_neg_extreme (protected)");
          continue;                                  // skip this candidate, keep scanning
        }
        removeIdx = i; removeZ = z; break;
      }
    }
    if (removeIdx < 0) return;

    Serial.print("removed_from_window: value=");
    Serial.print(win[removeIdx]);
    Serial.print("mm, z=");
    Serial.print(removeZ, 2);
    Serial.print(", idx=");
    Serial.print(removeIdx);
    Serial.println(", reason=|z|>Z_PRUNE");

    for (uint8_t j = removeIdx + 1; j < n; ++j) win[j-1] = win[j];
    n--;
  }
}

// ========= NON-BLOCKING PARSER =========
enum ParseState : uint8_t { WAIT_R = 0, DIG1, DIG2, DIG3, DIG4 };
static ParseState pstate = WAIT_R;
static char d0, d1, d2, d3;

static bool tryReadFrame(int &mm_out) {
  while (Serial1.available()) {
    char c = (char)Serial1.read();
    switch (pstate) {
      case WAIT_R: if (c == 'R') pstate = DIG1; break;
      case DIG1: if (c>='0'&&c<='9'){ d0=c; pstate=DIG2; } else pstate=WAIT_R; break;
      case DIG2: if (c>='0'&&c<='9'){ d1=c; pstate=DIG3; } else pstate=WAIT_R; break;
      case DIG3: if (c>='0'&&c<='9'){ d2=c; pstate=DIG4; } else pstate=WAIT_R; break;
      case DIG4:
        if (c>='0'&&c<='9') { d3=c;
          mm_out = (d0-'0')*1000 + (d1-'0')*100 + (d2-'0')*10 + (d3-'0');
          pstate = WAIT_R; return true;
        } else pstate = WAIT_R; break;
    }
  }
  return false;
}

// ========= OPTIONAL TRIGGER =========
static void maybeTrigger() {
#if USE_TRIGGER
  static unsigned long lastTrig = 0;
  if (millis() - lastTrig >= 50) { // ~20 Hz safe
    lastTrig = millis();
    digitalWrite(TRIGGER_PIN, HIGH);
    delayMicroseconds(25);
    digitalWrite(TRIGGER_PIN, LOW);
  }
#endif
}

// ========= CALIBRATION =========
static bool           calibrated   = false;
static unsigned long  calib_start  = 0;
static int            calib_buf[MAX_CAL_SAMPLES];
static uint16_t       calib_count  = 0;
static float          baseline     = 0.0f;

static float computeBaselineFiltered(int *buf, uint16_t &cnt) {
  uint16_t curN = cnt;
  for (uint8_t pass = 0; pass < CAL_MAX_PASSES; ++pass) {
    if (curN <= CAL_MIN_KEEP) break;
    float mu=0, sd=0; mean_std(buf, curN, mu, sd);
    if (sd < 1e-6f) return mu;
    uint16_t writeIdx=0, removed=0;
    for (uint16_t i=0;i<curN;++i) {
      float z = (buf[i] - mu) / sd;
      if (z > Z_CAL_POS_MAX && (curN - removed) > CAL_MIN_KEEP) { removed++; continue; }
      buf[writeIdx++] = buf[i];
    }
    curN = writeIdx;
    if (removed == 0) break;
  }
  float mu=0, sd=0; mean_std(buf, curN, mu, sd);
  cnt = curN;
  return mu;
}

// ========= NEW-NEGATIVE-DISCARD STREAK =========
static uint8_t neg_discard_streak = 0;  // counts consecutive NEW negative discards

// ========= SETUP / LOOP =========
void setup() {
  Serial.begin(230400);
  vextOn();
#if USE_TRIGGER
  pinMode(TRIGGER_PIN, OUTPUT);
  digitalWrite(TRIGGER_PIN, LOW);
#endif
  Serial1.begin(9600);

  calib_start = millis();
  calib_count = 0;
  calibrated  = false;
}

void loop() {
  maybeTrigger();

  int mm;
  static unsigned long lastProcess = 0;
  static unsigned      runPeriodMs = RUN_BASE_MS;  // adaptive period (1.0s or 0.5s)

  while (tryReadFrame(mm)) {
    unsigned long now = millis();

    // ----- Calibration -----
    if (!calibrated) {
      if (calib_count < MAX_CAL_SAMPLES) calib_buf[calib_count++] = mm;

      if ((now - calib_start) >= CALIB_DURATION_MS) {
        uint16_t kept = calib_count;
        baseline = computeBaselineFiltered(calib_buf, kept);
        calibrated = true;

        Serial.print("cal=0, CAL_DONE, baseline=");
        Serial.print(baseline, 2);
        Serial.print("mm, kept=");
        Serial.println(kept);

        n = 0;                // fresh window
        runPeriodMs = RUN_BASE_MS;  // start at 1.0 s
        neg_discard_streak = 0;
        protect_one_neg_extreme = 0;
      } else {
        Serial.print("cal=1, n=");
        Serial.print(calib_count);
        Serial.print(", last=");
        Serial.print(mm);
        Serial.println("mm");
      }
      continue;
    }

    // ----- Post-calibration: rate limit processing (0.5s / 1.0s) -----
    if (now - lastProcess < runPeriodMs) {
      continue; // consume bytes, process on schedule only
    }
    lastProcess = now;

    // Threshold check against baseline + leniency
    const float threshold = baseline + (float)LENIENCY_MM;
    if ((float)mm > threshold) {
      Serial.print("check sensor: ");
      Serial.print(mm);
      Serial.print("mm (> threshold ");
      Serial.print(threshold, 2);
      Serial.println(")");
      // Do NOT add to window when over threshold
      continue;
    }

    // Compute z for NEW reading vs current window BEFORE append
    float mu=0, sd=0, z=0;
    bool have_z=false;
    if (n > 0) {
      mean_std(win, n, mu, sd);
      if (n >= 2 && sd > Z_EPS) { z = (mm - mu) / sd; have_z = true; }
      else { z = 0.0f; }  // clamp when sd too small or window too small
    } else {
      z = 0.0f; // first values: no window yet
    }

    // Print the incoming value and its z
    Serial.print("distance=");
    Serial.print(mm);
    Serial.print("mm, z=");
    Serial.print(z, 2);
    Serial.print(", baseline=");
    Serial.print(baseline, 2);
    Serial.print(", period_ms=");
    Serial.print(runPeriodMs);
    Serial.print(", neg_discard_streak=");
    Serial.println(neg_discard_streak);

    // Adaptive period: go faster (0.5 s) if "major negative" z
    if (have_z && z <= Z_NEG_FAST) runPeriodMs = RUN_FAST_MS;
    else                           runPeriodMs = RUN_BASE_MS;

    // ---- Decide whether to append newest sample or discard as outlier ----
    bool is_extreme  = (have_z && fabsf(z) > Z_PRUNE);
    bool is_negative = (have_z && z < 0);

    if (is_extreme) {
      if (is_negative) {
        // NEW negative extreme: either accept (after 5 discards) or discard+count
        if (neg_discard_streak >= 5) {
          float z_before = z;

          // Force-accept this negative extreme
          push_shift_append(mm);

          // Reset streak and protect from immediate prune once
          neg_discard_streak = 0;
          protect_one_neg_extreme = 1;

          // Recalculate z for the just-appended item with updated window
          float mu2=0, sd2=0, z_after=0;
          mean_std(win, n, mu2, sd2);
          if (n >= 2 && sd2 > Z_EPS) z_after = (win[n-1] - mu2) / sd2;

          Serial.print("accept_due_to_neg_discard_streak_and_recalc: value=");
          Serial.print(mm);
          Serial.print("mm, z_before=");
          Serial.print(z_before, 2);
          Serial.print(", recalculated_z=");
          Serial.println(z_after, 2);

          // After append, we may still prune others:
          prune_window_extremes_verbose();
          continue;
        } else {
          // Count this discard toward the streak
          neg_discard_streak++;
          Serial.print("discarded_new_neg (streak=");
          Serial.print(neg_discard_streak);
          Serial.println(")");
          continue;
        }
      } else {
        // Positive extreme: discard and reset the negative discard streak
        neg_discard_streak = 0;
        Serial.println("discarded_new_pos");
        continue;
      }
    }

    // Not extreme (or no z yet) -> accept normally and reset streak
    push_shift_append(mm);
    neg_discard_streak = 0;

    // Prune older extremes in window (announce each)
    prune_window_extremes_verbose();
  }
}
