/*
  CubeCell + MaxBotix — Non-blocking, 10s calibration (pos-outlier filtered),
  baseline + 100 mm leniency, adaptive read rate (0.5s/1.0s).

  KEEP-AND-FLAG LOGIC:
    - Every parsed sample is written as a "measurement" JSON line.
    - Over-threshold -> write only (do NOT push into window).
    - Anomaly (|z| > Z_PRUNE):
        * positive -> write only (no push), reset neg streak
        * negative -> if streak < 5 -> write only (no push), streak++
                      if streak >= 5 -> force-accept (push), streak=0
    - Normal -> push into window, streak=0

  JSON OUTPUT (NDJSON):
    - cal_progress, cal_done
    - measurement:
        fields: mm, z, baseline_mm, is_anomaly (0/1), is_over_threshold (0/1),
                accepted (0/1), period_ms,
                forced_accept_neg_streak (0/1, optional),
                z_before (optional), z_after (optional)
*/

#include "Arduino.h"
#include "LoRaWan_APP.h"
#include <math.h>

// ========= CONFIG =========
#define USE_TRIGGER     0
#define TRIGGER_PIN     GPIO5

// Rolling window
static const uint8_t  W            = 5;
static const float    Z_EPS        = 1e-4f; // tame tiny sd

// Calibration
static const unsigned CALIB_DURATION_MS = 10000; // 10 s
static const uint16_t MAX_CAL_SAMPLES   = 600;
static const float    Z_CAL_POS_MAX     = 3.0f;  // drop positive outliers during cal
static const uint8_t  CAL_MAX_PASSES    = 5;
static const uint8_t  CAL_MIN_KEEP      = 10;

// Baseline leniency
static const int      LENIENCY_MM       = 100;   // baseline + 100 mm threshold

// Adaptive read periods (post-cal)
static const unsigned RUN_BASE_MS       = 600000;  // slowest: 1.0 s
static const unsigned RUN_FAST_MS       = 600000;   // fastest: 0.5 s
static const float    Z_NEG_FAST        = -2.5f; // go fast if newest z <= -2.5

// Anomaly threshold (no pruning; just flags)
static const float    Z_PRUNE           = 6.0f;  // extreme => is_anomaly=1

// ========= POWER =========
static inline void vextOn()  { pinMode(Vext, OUTPUT); digitalWrite(Vext, LOW); }
static inline void vextOff() { pinMode(Vext, OUTPUT); digitalWrite(Vext, HIGH); }

// ========= JSON HELPERS =========
static inline void json_begin() { Serial.print('{'); }
static inline void json_endln() { Serial.println('}'); }
static inline void json_sep()   { Serial.print(','); }

static inline void json_key(const char* k) {
  Serial.print('\"'); Serial.print(k); Serial.print("\":");
}
static inline void json_str(const char* s) {
  Serial.print('\"'); Serial.print(s); Serial.print('\"');
}
static inline void json_num(long v) { Serial.print(v); }
static inline void json_float(float v, uint8_t digits=2) { Serial.print(v, digits); }
static inline void json_event(const char* name) {
  json_begin();
  json_key("event"); json_str(name);
  json_sep(); json_key("t_ms"); json_num((long)millis());
}
static inline void json_kv_str(const char* k, const char* v) { json_sep(); json_key(k); json_str(v); }
static inline void json_kv_num(const char* k, long v)        { json_sep(); json_key(k); json_num(v); }
static inline void json_kv_f32(const char* k, float v, uint8_t d=2) { json_sep(); json_key(k); json_float(v, d); }

// ========= ROLLING WINDOW =========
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

// ========= NON-BLOCKING PARSER (MaxBotix "R####") =========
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

// ========= NEGATIVE-ANOMALY DISCARD STREAK =========
static uint8_t neg_discard_streak = 0;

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

        // JSON: cal_done
        json_event("cal_done");
        json_kv_f32("baseline_mm", baseline, 2);
        json_kv_num("kept", kept);
        json_endln();

        n = 0;                 // fresh window
        runPeriodMs = RUN_BASE_MS;
        neg_discard_streak = 0;
      } else {
        // JSON: cal_progress
        json_event("cal_progress");
        json_kv_num("cal", 1);
        json_kv_num("count", calib_count);
        json_kv_num("last_mm", mm);
        json_endln();
      }
      continue;
    }

    // ----- Post-calibration: rate limit processing (0.5s / 1.0s) -----
    if (now - lastProcess < runPeriodMs) {
      continue; // consume bytes, process on schedule only
    }
    lastProcess = now;

    // Threshold vs baseline + leniency (flag only; no push)
    const float threshold = baseline + (float)LENIENCY_MM;

    // Compute z for NEW reading vs current window BEFORE append
    float mu=0, sd=0, z=0;
    bool have_z=false;
    if (n > 0) {
      mean_std(win, n, mu, sd);
      if (n >= 2 && sd > Z_EPS) { z = (mm - mu) / sd; have_z = true; }
      else { z = 0.0f; }
    } else {
      z = 0.0f;
    }

    // Adaptive period: go faster (0.5 s) if major negative z
    if (have_z && z <= Z_NEG_FAST) runPeriodMs = RUN_FAST_MS;
    else                           runPeriodMs = RUN_BASE_MS;

    // ---- Flags ----
    bool is_anomaly        = (have_z && fabsf(z) > Z_PRUNE);
    bool is_over_threshold = ((float)mm > threshold);

    // ---- Decide acceptance into rolling window ----
    bool accepted = false;
    bool forced_accept_neg_streak = false;
    float z_before = z;
    float z_after  = 0.0f;

    if (is_over_threshold) {
      // Over-threshold never goes into window
      accepted = false;
      // Reset streak? Over-threshold is typically positive jump; keep neutral (no change)
      // If you prefer reset: neg_discard_streak = 0;
    } else if (is_anomaly) {
      if (have_z && z < 0) {
        // Negative anomaly
        if (neg_discard_streak >= 5) {
          // Force-accept this one into the window
          push_shift_append(mm);
          accepted = true;
          forced_accept_neg_streak = true;

          // Recalculate z_after using updated window
          float mu2=0, sd2=0; mean_std(win, n, mu2, sd2);
          if (n >= 2 && sd2 > Z_EPS) z_after = (win[n-1] - mu2) / sd2;

          neg_discard_streak = 0; // reset after forced accept
        } else {
          // Write-only, no push
          accepted = false;
          neg_discard_streak++;
        }
      } else {
        // Positive anomaly -> write-only, no push; reset streak
        accepted = false;
        neg_discard_streak = 0;
      }
    } else {
      // Normal reading -> accept into window and reset streak
      push_shift_append(mm);
      accepted = true;
      neg_discard_streak = 0;
    }

    // ---- Emit unified measurement line ----
    json_event("measurement");
    json_kv_num("mm", mm);
    json_kv_f32("z", z_before, 2);
    json_kv_f32("baseline_mm", baseline, 2);
    json_kv_num("is_anomaly",        is_anomaly ? 1 : 0);
    json_kv_num("is_over_threshold", is_over_threshold ? 1 : 0);
    json_kv_num("accepted",          accepted ? 1 : 0);
    if (forced_accept_neg_streak) {
      json_kv_num("forced_accept_neg_streak", 1);
      json_kv_f32("z_after", z_after, 2);
    }
    json_kv_num("neg_discard_streak", (long)neg_discard_streak);
    json_kv_num("period_ms", (long)runPeriodMs);
    json_endln();
  }
}
