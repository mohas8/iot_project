#include <Arduino.h>
#include <DHTesp.h>
#include <ESP32Servo.h>

/*** PINS ***/
static const int PIN_DHT      = 4;    // DHT11 (real)
static const int PIN_UV_REAL  = 14;   // UV analog (real)
static const int PIN_POT_UV   = 35;   // SIM: UV pot
static const int PIN_POT_TEMP = 32;   // SIM: TEMP pot
static const int PIN_R = 25, PIN_G = 26, PIN_B = 27;   // RGB (PWM)
static const int PIN_BUZZER = 23;     // buzzer via transistor (HIGH = ON by default)
static const int PIN_SERVO  = 5;      // servo signal
static const int BTN_SIM    = 13;     // SIM toggle → 3V3 (INPUT_PULLDOWN)

/*** OPTIONS & THRESHOLDS ***/
static const bool  COMMON_ANODE     = false;   // RGB type
static const bool  BUZZ_ACTIVE_HIGH = true;    // set false if wiring is inverted
static const bool  PASSIVE_BUZZER   = false;   // true = tone output (passive buzzer)

static const float UVI_TRIG_TH      = 8.0f;    // rising: go 180°
static const float UVI_CLEAR_TH     = 6.0f;    // falling: go back
static const float TEMP_BEEP_TH     = 35.0f;   // beep when TEMP crosses up
static const float TEMP_BEEP_CLR    = 34.0f;   // clear below this
static const int   TEMP_BEEP_COUNT  = 5;       // 5 beeps
static const int   TEMP_BEEP_ON_MS  = 320;     // longer pulse to feel louder
static const int   TEMP_BEEP_OFF_MS = 120;

static const float SIM_TEMP_MIN     = 15.0f;   // 0..3.3V -> 15..45 °C
static const float SIM_TEMP_MAX     = 45.0f;

/*** TIMING ***/
static const uint32_t DHT_MS = 2500;
static const uint32_t UV_MS  = 300;
static const uint32_t DEBOUNCE_MS = 25;

/*** UV map (real sensor) ***/
static const float uv_mv_zero_real  = 120.0f;
static const float uv_mv_uvi11_real = 2800.0f;

/*** RISK (NOAA-like) ***/
// UV: 0–2 NORMAL, 3–5 CAUTION, 6–10 WARNING, 11+ DANGER
// HI: <32 NORMAL, 32–40 CAUTION, 41–53 WARNING, >=54 DANGER
enum Risk { R_NORMAL, R_CAUTION, R_WARNING, R_DANGER };
static inline Risk riskFromUV(float uvi){
  if(uvi>=11) return R_DANGER;
  if(uvi>=6)  return R_WARNING;
  if(uvi>=3)  return R_CAUTION;
  return R_NORMAL;
}
static inline Risk riskFromHI(float hi){
  if(hi>=54) return R_DANGER;
  if(hi>=41) return R_WARNING;
  if(hi>=32) return R_CAUTION;
  return R_NORMAL;
}
static inline const char* riskText(Risk r){
  switch(r){case R_NORMAL:return "NORMAL";case R_CAUTION:return "CAUTION";
            case R_WARNING:return "WARNING";default:return "DANGER";}
}

/*** GLOBALS ***/
DHTesp dht;
Servo  servo;
bool   servoAttached=false;
int    currentDeg=0, prevDegBeforeUV=0;
bool   uvEventActive=false;     // currently holding at 180°
bool   highTempActive=false;    // latched ≥35 °C
bool   simEnabled=false;
uint32_t lastUV=0, lastDHT=0;

/*** measurements ***/
float T=NAN, RH=NAN, HI=NAN, UVI=0, UVmV=0;

/*** SIM UV calibration (manual: 'z' and 'x') ***/
float sim_uv_zero_mv = 0.0f;      // set with 'z' (current mV → UVI 0)
float sim_uv_max_mv  = 3300.0f;   // set with 'x' (current mV → UVI 11)

/*** filters ***/
float uv_mv_ema=NAN, tp_mv_ema=NAN;

/*** RGB PWM ***/
static const int CH_R=0, CH_G=1, CH_B=2;
static inline void setRGB(uint8_t r,uint8_t g,uint8_t b){
  if(COMMON_ANODE){ r=255-r; g=255-g; b=255-b; }
  ledcWrite(CH_R,r); ledcWrite(CH_G,g); ledcWrite(CH_B,b);
}

/*** BUZZER ***/
static const int BUZZ_CH = 3;         // separate LEDC channel for passive buzzer
static const int BUZZ_TONE_HZ = 2500; // tone for passive buzzer

inline void buzzOn(){
  if(PASSIVE_BUZZER){ ledcWriteTone(BUZZ_CH, BUZZ_TONE_HZ); }
  else{ digitalWrite(PIN_BUZZER, BUZZ_ACTIVE_HIGH ? HIGH : LOW); }
}
inline void buzzOff(){
  if(PASSIVE_BUZZER){ ledcWriteTone(BUZZ_CH, 0); }
  else{ digitalWrite(PIN_BUZZER, BUZZ_ACTIVE_HIGH ? LOW : HIGH); }
}
void beepBurst(int count=TEMP_BEEP_COUNT, int onMs=TEMP_BEEP_ON_MS, int offMs=TEMP_BEEP_OFF_MS){
  for(int i=0;i<count;i++){ buzzOn(); delay(onMs); buzzOff(); delay(offMs); }
}

/*** SERVO ***/
void servoAttachOnce(){
  if(!servoAttached){ servo.setPeriodHertz(50); servo.attach(PIN_SERVO, 500, 2400); servoAttached=true; }
}
void servoDetachQuiet(){ if(servoAttached){ servo.detach(); servoAttached=false; } }
int clampi(int v,int a,int b){ return v<a?a:(v>b?b:v); }
void softMoveTo(int target){
  target = clampi(target, 0, 180);
  if(target==currentDeg) return;
  servoAttachOnce();
  int step = (target>currentDeg)?3:-3;
  for(int a=currentDeg; a!=target; a+=step){ servo.write(a); delay(12); }
  servo.write(target); currentDeg=target;
  delay(120);
  servoDetachQuiet();
}

/*** ANALOG HELPERS ***/
float ema(float x, float &y, float alpha){ if(isnan(y)) y=x; else y += alpha*(x-y); return y; }
float avgMilliVolts(int pin, int N=16){
  analogSetPinAttenuation(pin, ADC_11db);
  uint32_t s=0; for(int i=0;i<N;i++){ s += analogReadMilliVolts(pin); delayMicroseconds(150); }
  return (float)s / N;
}
float uviFromReal(float mv){
  float span = max(50.0f, uv_mv_uvi11_real - uv_mv_zero_real);
  float u = (mv - uv_mv_zero_real) * (11.0f / span);
  if(u<0)u=0; if(u>12.5f)u=12.5f; return u;
}
float uviFromSim(float mv){
  float z = sim_uv_zero_mv;
  float M = sim_uv_max_mv;
  if(M < z + 100.0f) M = z + 100.0f; // ensure ≥100 mV span
  if(mv < z) mv = z;
  if(mv > M) mv = M;
  float u = (mv - z) * (11.0f / (M - z));
  if(u<0)u=0; if(u>12.5f)u=12.5f; return u;
}

/*** BUTTON (debounced) ***/
struct Debounced{ int pin; bool stable=false, raw=false; uint32_t t=0; Debounced(int p):pin(p){} };
Debounced bSim(BTN_SIM);
bool updateBtn(Debounced& b){
  bool r=digitalRead(b.pin); uint32_t n=millis();
  if(r!=b.raw){ b.raw=r; b.t=n; }
  if(n-b.t>=DEBOUNCE_MS && b.stable!=b.raw){ b.stable=b.raw; return true; }
  return false;
}
bool pressed(const Debounced& b){ return b.stable; }

/*** RESET for clean start ***/
void resetState(){
  uvEventActive=false; highTempActive=false;
  uv_mv_ema=NAN; tp_mv_ema=NAN;
  T=RH=HI=NAN; UVI=0; UVmV=0;
  lastUV=lastDHT=0;
  currentDeg=0; prevDegBeforeUV=0;
  servoDetachQuiet();
  setRGB(0,0,0);
  // discard initial ADC conversions
  for(int i=0;i<16;i++){ analogReadMilliVolts(PIN_POT_UV); analogReadMilliVolts(PIN_POT_TEMP); delay(5); }
}

/*** SETUP ***/
void setup(){
  Serial.begin(115200); delay(300);

  ledcSetup(CH_R,5000,8); ledcSetup(CH_G,5000,8); ledcSetup(CH_B,5000,8);
  ledcAttachPin(PIN_R,CH_R); ledcAttachPin(PIN_G,CH_G); ledcAttachPin(PIN_B,CH_B);
  setRGB(0,0,0);

  pinMode(PIN_BUZZER, OUTPUT);
  if(PASSIVE_BUZZER){ ledcAttachPin(PIN_BUZZER, BUZZ_CH); ledcWriteTone(BUZZ_CH, 0); }
  else{ digitalWrite(PIN_BUZZER, BUZZ_ACTIVE_HIGH ? LOW : HIGH); }

  dht.setup(PIN_DHT, DHTesp::DHT11);
  analogSetPinAttenuation(PIN_UV_REAL,  ADC_11db);
  analogSetPinAttenuation(PIN_POT_UV,   ADC_11db);
  analogSetPinAttenuation(PIN_POT_TEMP, ADC_11db);

  pinMode(BTN_SIM, INPUT_PULLDOWN);
  servoDetachQuiet();
  resetState();

  Serial.println("SIM OFF=real | SIM ON=pots. Minimal status below.");
}

/*** LOOP ***/
void loop(){
  // Minimal serial commands for SIM UV calibration
  if(Serial.available()){
    char c = Serial.read();
    if(c=='z'||c=='Z'){ sim_uv_zero_mv = UVmV; Serial.println("SIM UV zero set."); }
    if(c=='x'||c=='X'){ sim_uv_max_mv  = UVmV; Serial.println("SIM UV max set."); }
    if(c=='c'||c=='C'){ sim_uv_zero_mv = 0.0f; sim_uv_max_mv = 3300.0f; Serial.println("SIM UV cal cleared."); }
  }

  // SIM toggle; drop servo hold immediately on toggle
  if(updateBtn(bSim) && pressed(bSim)){
    simEnabled = !simEnabled;
    if(uvEventActive){ softMoveTo(prevDegBeforeUV); uvEventActive=false; }
    uv_mv_ema=NAN; tp_mv_ema=NAN; // fresh filters for new mode
  }

  uint32_t now = millis();

  // ---- UV path ----
  if(now - lastUV >= UV_MS){
    lastUV = now;

    if(simEnabled){
      float mv_raw = avgMilliVolts(PIN_POT_UV, 24);
      float mv     = ema(mv_raw, uv_mv_ema, 0.25f);
      UVmV = mv;
      UVI  = uviFromSim(mv);          // manual-calibrated SIM map
    }else{
      float mv = avgMilliVolts(PIN_UV_REAL, 16);
      UVmV = mv;
      UVI  = uviFromReal(mv);         // real sensor map
    }

    // one-shot UV servo
    if(!uvEventActive && UVI >= UVI_TRIG_TH){
      prevDegBeforeUV = currentDeg;
      softMoveTo(180);
      uvEventActive = true;
    }else if(uvEventActive && UVI <= UVI_CLEAR_TH){
      softMoveTo(prevDegBeforeUV);
      uvEventActive = false;
    }
  }

  // ---- TEMP/HUM + beep rule ----
  if(now - lastDHT >= DHT_MS){
    lastDHT = now;

    float usedT=NAN, usedRH=NAN;
    if(simEnabled){
      float mv_raw = avgMilliVolts(PIN_POT_TEMP, 24);
      float mv     = ema(mv_raw, tp_mv_ema, 0.25f);
      usedT = SIM_TEMP_MIN + (mv/3300.0f) * (SIM_TEMP_MAX - SIM_TEMP_MIN);
      usedRH = 55.0f;
      // approximate HI (Steadman's/NOAA polynomial)
      float Tf = usedT*9/5 + 32;
      float HI_f = -42.379 + 2.04901523*Tf + 10.14333127*usedRH
                 - 0.22475541*Tf*usedRH - 0.00683783*Tf*Tf
                 - 0.05481717*usedRH*usedRH + 0.00122874*Tf*Tf*usedRH
                 + 0.00085282*Tf*usedRH*usedRH - 0.00000199*Tf*Tf*usedRH*usedRH;
      HI = (HI_f - 32)*5/9;
    }else{
      TempAndHumidity th = dht.getTempAndHumidity();
      if(dht.getStatus()==DHTesp::ERROR_NONE && !isnan(th.temperature) && !isnan(th.humidity)){
        usedT = th.temperature; usedRH = th.humidity;
        HI = dht.computeHeatIndex(usedT, usedRH, false);
      }else{
        usedT=NAN; usedRH=NAN; HI=NAN;
      }
    }

    // 5-beep burst on upward crossing
    if(!isnan(usedT)){
      if(!highTempActive && usedT >= TEMP_BEEP_TH){ beepBurst(); highTempActive = true; }
      else if(highTempActive && usedT <= TEMP_BEEP_CLR){ highTempActive = false; }
    }

    // Risk + RGB
    Risk r_uv = riskFromUV(UVI);
    Risk r_hi = isnan(HI) ? R_NORMAL : riskFromHI(HI);
    Risk r = (Risk)max((int)r_uv, (int)r_hi);

    switch(r){
      case R_NORMAL:  setRGB(0,180,0);   break;
      case R_CAUTION: setRGB(200,130,0); break;
      case R_WARNING: setRGB(200,0,0);   break;
      case R_DANGER:  setRGB(220,0,180); break;
    }

    // Minimal status line
    Serial.printf("SIM=%s | Risk=%s | T=%s RH=%s HI=%s | UV=%.0f mV (UVI=%.2f) | Servo=%d%s\n",
      simEnabled?"ON":"OFF", riskText(r),
      isnan(usedT)?"N/A":String(usedT,1).c_str(),
      isnan(usedRH)?"N/A":String(usedRH,1).c_str(),
      isnan(HI)?"N/A":String(HI,1).c_str(),
      UVmV, UVI, currentDeg, uvEventActive?" (HOLD)":"");
  }
}
