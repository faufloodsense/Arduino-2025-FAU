/*
  CubeCell + MaxBotix — Non-blocking with 10s calibration, outlier filtering,
  baseline + leniency, and post-calibration rate limiting

  Calibration (10s):
    - Collect samples
    - Remove major positive outliers (z > Z_CAL_POS_MAX)
    - baseline = mean(remaining)

  Run:
    - threshold = baseline + LENIENCY_MM
    - Only process once every RUN_PERIOD_MS (default 3000 ms = 3s)
    - If reading > threshold: print "check sensor" and skip
    - Else: accept, compute z vs window, print
*/

#include "Arduino.h"
#include "LoRaWan_APP.h"
#include <math.h>

// ========= CONFIG =========
#define USE_TRIGGER     0
#define TRIGGER_PIN     GPIO5

static const uint8_t  W = 5;
static const float    Z_EPS = 1e-6f;

static const unsigned CALIB_DURATION_MS = 10000;
static const uint16_t MAX_CAL_SAMPLES   = 600;
static const float    Z_CAL_POS_MAX     = 3.0f;
static const uint8_t  CAL_MAX_PASSES    = 5;
static const uint8_t  CAL_MIN_KEEP      = 10;

static const int      LENIENCY_MM       = 25;

// ⬇️ New: run phase rate limit
static const unsigned RUN_PERIOD_MS     = 1000;  // once every 3s

// ========= POWER =========
static inline void vextOn()  { pinMode(Vext, OUTPUT); digitalWrite(Vext, LOW); }
static inline void vextOff() { pinMode(Vext, OUTPUT); digitalWrite(Vext, HIGH); }

// ========= WINDOW =========
static int     win[W];
static uint8_t n = 0;

static void push_shift_append(int v) {
  if (n < W) win[n++] = v;
  else {
    for (uint8_t i = 1; i < W; ++i) win[i-1] = win[i];
    win[W-1] = v;
  }
}

static void mean_std(const int *arr, uint16_t cnt, float &mu, float &sd) {
  if (cnt == 0) { mu=0; sd=0; return; }
  long long sum=0; for(uint16_t i=0;i<cnt;++i) sum += arr[i];
  mu = (float)sum / cnt;
  if (cnt == 1) { sd=0; return; }
  double var=0; for(uint16_t i=0;i<cnt;++i){ double d=arr[i]-mu; var+=d*d; }
  sd = sqrt(var / cnt);
}

// ========= PARSER =========
enum ParseState: uint8_t {WAIT_R=0,DIG1,DIG2,DIG3,DIG4};
static ParseState pstate=WAIT_R;
static char d0,d1,d2,d3;

static bool tryReadFrame(int &mm_out){
  while(Serial1.available()){
    char c=(char)Serial1.read();
    switch(pstate){
      case WAIT_R: if(c=='R') pstate=DIG1; break;
      case DIG1: if(c>='0'&&c<='9'){d0=c;pstate=DIG2;} else pstate=WAIT_R; break;
      case DIG2: if(c>='0'&&c<='9'){d1=c;pstate=DIG3;} else pstate=WAIT_R; break;
      case DIG3: if(c>='0'&&c<='9'){d2=c;pstate=DIG4;} else pstate=WAIT_R; break;
      case DIG4:
        if(c>='0'&&c<='9'){
          d3=c;
          mm_out=(d0-'0')*1000+(d1-'0')*100+(d2-'0')*10+(d3-'0');
          pstate=WAIT_R;
          return true;
        } else pstate=WAIT_R;
        break;
    }
  }
  return false;
}

// ========= CALIBRATION =========
static bool           calibrated=false;
static unsigned long  calib_start=0;
static int            calib_buf[MAX_CAL_SAMPLES];
static uint16_t       calib_count=0;
static float          baseline=0.0f;

static float computeBaselineFiltered(int *buf,uint16_t &cnt){
  uint16_t curN=cnt;
  for(uint8_t pass=0; pass<CAL_MAX_PASSES; ++pass){
    if(curN<=CAL_MIN_KEEP) break;
    float mu=0,sd=0; mean_std(buf,curN,mu,sd);
    if(sd<1e-6f) return mu;
    uint16_t writeIdx=0,removed=0;
    for(uint16_t i=0;i<curN;++i){
      float z=(buf[i]-mu)/sd;
      if(z> Z_CAL_POS_MAX && (curN-removed)>CAL_MIN_KEEP){removed++;continue;}
      buf[writeIdx++]=buf[i];
    }
    curN=writeIdx;
    if(removed==0) break;
  }
  float mu=0,sd=0; mean_std(buf,curN,mu,sd);
  cnt=curN;
  return mu;
}

// ========= SETUP / LOOP =========
void setup(){
  Serial.begin(230400);
  vextOn();
  Serial1.begin(9600);
  calib_start=millis();
  calib_count=0;
  calibrated=false;
}

void loop(){
  int mm;
  static unsigned long lastRun=0;

  while(tryReadFrame(mm)){
    unsigned long now=millis();

    // --- Calibration phase ---
    if(!calibrated){
      if(calib_count<MAX_CAL_SAMPLES) calib_buf[calib_count++]=mm;
      if((now-calib_start)>=CALIB_DURATION_MS){
        uint16_t kept=calib_count;
        baseline=computeBaselineFiltered(calib_buf,kept);
        calibrated=true;
        Serial.print("cal=0, CAL_DONE, baseline=");
        Serial.print(baseline,2);
        Serial.print("mm, kept=");
        Serial.println(kept);
        n=0;
      } else {
        Serial.print("cal=1, n=");
        Serial.print(calib_count);
        Serial.print(", last=");
        Serial.print(mm);
        Serial.println("mm");
      }
      continue;
    }

    // --- Run phase (once every RUN_PERIOD_MS) ---
    if(now - lastRun < RUN_PERIOD_MS) continue;
    lastRun = now;

    float threshold=baseline+LENIENCY_MM;
    if((float)mm>threshold){
      Serial.print("check sensor: ");
      Serial.print(mm);
      Serial.print("mm (> threshold ");
      Serial.print(threshold,2);
      Serial.println(")");
      continue;
    }

    float mu=0,sd=0,z=0;
    bool have_z=false;
    if(n>0){ mean_std(win,n,mu,sd); if(n>=2&&sd>Z_EPS){ z=(mm-mu)/sd; have_z=true; } }

    Serial.print("distance="); Serial.print(mm); Serial.print("mm, z=");
    if(have_z) Serial.print(z,2); else Serial.print("0.00");
    Serial.print(", baseline="); Serial.print(baseline,2);
    Serial.print(", threshold="); Serial.println(threshold,2);

    push_shift_append(mm);
  }
}
