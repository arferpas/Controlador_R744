// VERSION: INDUSTRIAL059_R744_4NTC_2PRESION_PID_ALARM_WDT_UIv16_DEEPSEEK_GASCOOLER_VEE
// BUILD STAMP (chat): 2025-12-29 11:45:00 CET Europe/Madrid
// NUEVO v59: CONTROL INTELIGENTE GAS COOLER (PIN22) + VEE (PIN26)
// - GPIO22: DO_GAS_COOLER (control inteligente basado en temperatura y subenfriamiento)
// - GPIO26: DO_VEE (ON/OFF con RUN)
// - Control basado en:
//   1. Temperatura entrada intercambiador (PIN36/T4)
//   2. Subenfriamiento real R744 (presión alta vs temperatura líquido)
//   3. Fórmula aproximada saturación R744: Tsat = 0.3493*P - 25.0
// - Umbrales ajustables por Modbus:
//   * T_entrada_max (20°C por defecto)
//   * T_entrada_min (15°C por defecto)  
//   * SC_deseado (5°C subenfriamiento por defecto)
//
// CORRECCIONES v58: PIN16 OFF -> sistema completamente parado (no responde)
// - Cuando PIN16 = OFF (HIGH): bucle infinito de espera
// - No procesa sensores, alarmas, PID, Web, Modbus
// - Salidas apagadas
// - Contador runtime parado
// - Solo revive cuando PIN16 = ON (LOW)

const char* BUILD_STAMP = "2025-12-29 11:45:00 CET Europe/Madrid - GASCOOLER_VEE";

#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <math.h>
#include <time.h>
#include "esp_task_wdt.h"

// BUILD STAMP (compilación): usa __DATE__/__TIME__ del compilador
#ifndef BUILD_STAMP
#define BUILD_STAMP __DATE__ " " __TIME__
#endif

// ===================== HW MAP =====================
// Outputs
static const int DO_RUN   = 23;  // RUN variador compresor (HIGH activo)
static const int DO_ALM   = 18;  // Alarma general (HIGH activo)
static const int PWM_PIN  = 25;  // PWM a variador (0-10V externo)
static const int DO_VEE   = 26;  // Válvula de expansión electrónica (ON/OFF con RUN)
static const int DO_GAS_COOLER = 22; // GAS COOLER (control inteligente)

// Analog inputs (ADC1)
static const int PA_PIN   = 34;  // Presión alta 4-20mA
static const int PB_PIN   = 35;  // Presión baja/aspiración 4-20mA

static const int NTC1_PIN = 32;  // Temp aspiración
static const int NTC2_PIN = 33;  // Temp líquido (después intercambiador)
static const int NTC3_PIN = 39;  // Temp descarga
static const int NTC4_PIN = 36;  // Temp antes intercambiador (T4 - entrada GAS COOLER)

// Digital inputs (NC seguridad: OK=LOW, FALLO=HIGH)
static const int DI_PS_HIGH = 27; // Presostato alta mecánico
static const int DI_PS_LOW  = 14; // Presostato baja mecánico
static const int DI_VFD_ALM = 12; // Alarma variador
static const int DI_EMERG   = 13; // Emergencia
static const int DI_MAIN_ON = 16; // Botón ON/OFF general (LOW=ON, HIGH=OFF)
static const int DI_RUN_TOG = 17; // Pulsador marcha/paro (toggle)

// ===================== Preferences =====================
Preferences prefs;
WebServer server(80);

// ===================== AP/STA =====================
const char* AP_SSID = "El inmortal";
const char* AP_PASS = "El_inmortal";

String sta_ssid = "";
String sta_pass = "";

// ===================== Helpers: time/log =====================
static String tsNow() {
  time_t now;
  time(&now);
  if (now > 1700000000) {
    struct tm t;
    localtime_r(&now, &t);
    char buf[24];
    strftime(buf, sizeof(buf), "%Y-%m-%d %H:%M:%S", &t);
    return String(buf);
  }
  return String("UP ") + String(millis()) + "ms";
}

static void logTS(const String& msg) {
  Serial.print("["); Serial.print(tsNow()); Serial.print("] ");
  Serial.println(msg);
}

// ===================== ADC helpers =====================
static float ema(float prev, float sample, float alpha) { return prev + alpha * (sample - prev); }

static int adcReadAvg(int pin, int samples) {
  (void)analogRead(pin);
  delayMicroseconds(150);
  long sum = 0;
  for (int i=0; i<samples; i++) {
    sum += analogRead(pin);
    delayMicroseconds(150);
  }
  return (int)(sum / samples);
}

static int adcReadMilliVoltsAvg(int pin, int samples) {
  (void)analogReadMilliVolts(pin);
  delayMicroseconds(150);
  long sum = 0;
  for (int i=0; i<samples; i++) {
    sum += analogReadMilliVolts(pin);
    delayMicroseconds(150);
  }
  return (int)(sum / samples);
}

// ===================== TripTimer =====================
class TripTimer {
public:
  TripTimer() : delayMs_(0), active_(false), started_(false), t0_(0) {}

  void setDelayMs(uint32_t d) { delayMs_ = d; }
  void reset() { active_ = false; started_ = false; t0_ = 0; }

  bool update(bool condition, uint32_t nowMs) {
    if (!condition) {
      active_ = false;
      started_ = false;
      return active_;
    }
    if (!started_) {
      started_ = true;
      t0_ = nowMs;
      active_ = (delayMs_ == 0);
      return active_;
    }
    if (!active_ && (nowMs - t0_ >= delayMs_)) active_ = true;
    return active_;
  }

  bool isActive() const { return active_; }

private:
  uint32_t delayMs_;
  bool active_;
  bool started_;
  uint32_t t0_;
};

// ===================== Sensor processing =====================
static const float SHUNT_OHM = 100.0f;
static const float FAULT_LOW_MA  = 3.6f;
static const float FAULT_HIGH_MA = 22.0f;
static const uint8_t FAULT_DEBOUNCE = 3;

static const float EMA_ALPHA_P = 0.12f;
static const float EMA_ALPHA_T = 0.10f;

static const uint32_t SENSOR_PERIOD_MS = 250;
static const uint32_t LOGIC_PERIOD_MS  = 50;
static const uint32_t PID_PERIOD_MS    = 200;

// Pressures raw/filtered
float pA_v=0, pA_v_f=0, pA_mA=0, pA_mA_f=0, pA_bar=0;
int16_t pA_barx10=0;
uint16_t pA_mAx1000=0;
bool pA_loopFault=false, pA_loopFault_prev=false; uint8_t pA_faultCount=0;

float pB_v=0, pB_v_f=0, pB_mA=0, pB_mA_f=0, pB_bar=0;
int16_t pB_barx10=0;
uint16_t pB_mAx1000=0;
bool pB_loopFault=false, pB_loopFault_prev=false; uint8_t pB_faultCount=0;

// Pressure scaling (4..20mA -> min..max)
int16_t pA_scaleMinBarX10 = 0;    // 0.0
int16_t pA_scaleMaxBarX10 = 400;  // 40.0
int16_t pB_scaleMinBarX10 = 0;
int16_t pB_scaleMaxBarX10 = 400;

// NTC temps
float t1C=0,t1C_f=0; int16_t t1X10=0;
float t2C=0,t2C_f=0; int16_t t2X10=0;
float t3C=0,t3C_f=0; int16_t t3X10=0;
float t4C=0,t4C_f=0; int16_t t4X10=0;

// ===================== GAS COOLER Control Variables =====================
float pa_sat_temp_C = 0.0f;          // Temperatura saturación R744 calculada
float subcooling_real_C = 0.0f;      // Subenfriamiento real
bool gasCoolerActive = false;        // Estado del GAS COOLER
bool veeActive = false;              // Estado de la VEE

// Umbrales ajustables (x0.1 unidades para Modbus)
int16_t gasCooler_T_entry_max_X10 = 200;  // 20.0°C por defecto
int16_t gasCooler_T_entry_min_X10 = 150;  // 15.0°C por defecto  
int16_t gasCooler_SC_desired_X10 = 50;    // 5.0°C subenfriamiento deseado

// Fórmula saturación R744 (CO₂): Tsat(°C) = 0.3493 * P(bar) - 25.0
static float calculateR744SaturationTemp(float pressure_bar) {
    // Fórmula aproximada para CO₂, válida 20-40 bar, error ±1°C
    return 0.3493f * pressure_bar - 25.0f;
}

// ===================== Config: alarms thresholds/delays =====================
uint16_t paAlarmDelayS = 2;
uint16_t pbAlarmDelayS = 2;
uint16_t t1AlarmDelayS = 2;
uint16_t t2AlarmDelayS = 2;
uint16_t t3AlarmDelayS = 2;
uint16_t t4AlarmDelayS = 2;

int16_t paAlarmMinBarX10 = 0;
int16_t paAlarmMaxBarX10 = 400;
int16_t pbAlarmMinBarX10 = 0;
int16_t pbAlarmMaxBarX10 = 200;

int16_t t1MinX10 = -200;
int16_t t1MaxX10 = 600;
int16_t t2MinX10 = -200;
int16_t t2MaxX10 = 600;
int16_t t3MinX10 = -200;
int16_t t3MaxX10 = 1200;
int16_t t4MinX10 = -200;
int16_t t4MaxX10 = 600;

// ===================== Alarm states (NO bits) =====================
bool almEmergency=false;
bool almVfd=false;
bool almPsHigh=false;
bool almPsLow=false;

bool almPaLow=false, almPaHigh=false;
bool almPbLow=false, almPbHigh=false;

bool almT1Low=false, almT1High=false;
bool almT2Low=false, almT2High=false;
bool almT3Low=false, almT3High=false;
bool almT4Low=false, almT4High=false;

bool almPaLoop=false, almPbLoop=false;

bool alarmGeneral=false;
uint16_t alarmCodeFirst = 0;

// TripTimers
TripTimer ttPaLow, ttPaHigh, ttPbLow, ttPbHigh;
TripTimer ttT1Low, ttT1High, ttT2Low, ttT2High, ttT3Low, ttT3High, ttT4Low, ttT4High;

// ===================== Control / RUN / PID =====================
bool mainOn=false;
bool cmdRun=false;
bool almBypass = false;
bool almMuteAll = false;
bool runActive=false;
bool startDelayActive=false;
uint32_t startDelayStartMs=0;

uint16_t startDelayS = 3;

// PID config
uint16_t pidMode = 1;
uint16_t pidSetpointBarX10 = 25;
uint16_t pidKpX100 = 150;
uint16_t pidKiX1000 = 25;
uint16_t pidKdX100 = 0;
uint16_t pidOutMinX10 = 0;
uint16_t pidOutMaxX10 = 1000;
uint16_t pidSampleMs = 200;

uint16_t pwmFreqHz = 5000;
uint16_t pwmResBits = 12;

uint16_t manualPwmX10 = 0;

// PID runtime
float pid_i = 0.0f;
float pid_prevErr = 0.0f;
float pid_prevPV = 0.0f;
uint32_t lastPidMs = 0;

uint32_t pwmDuty = 0;
uint16_t pidOutX10 = 0;

// ===================== Runtime counter (persistent) =====================
uint32_t runSeconds = 0;
uint32_t lastRunAccMs = 0;
uint32_t lastPersistMs = 0;

// ===================== Scheduler =====================
uint32_t lastSensorMs=0, lastLogicMs=0;

// ===================== WDT =====================
uint16_t wdtTimeoutS = 8;

// ===================== Modbus TCP =====================
WiFiServer modbusServer(502);
WiFiClient modbusClient;

// ---------------- MODBUS MAP (BASE 0) ----------------
const uint16_t REG_DI_MAIN_ON      = 0;
const uint16_t REG_CMD_RUN         = 1;
const uint16_t REG_DI_VFD_ALM      = 2;
const uint16_t REG_DI_EMERG        = 3;
const uint16_t REG_DI_PS_LOW       = 4;
const uint16_t REG_DI_PS_HIGH      = 5;
const uint16_t REG_DO_RUN          = 6;
const uint16_t REG_T1              = 7;
const uint16_t REG_DO_ALM          = 8;
const uint16_t REG_T2              = 9;
const uint16_t REG_T3              = 10;

const uint16_t REG_PA_MA           = 11;
const uint16_t REG_PA_BAR          = 12;
const uint16_t REG_PA_SCALE_MIN    = 13;
const uint16_t REG_PA_SCALE_MAX    = 14;
const uint16_t REG_PA_LOOP_FAULT   = 15;

const uint16_t REG_PB_MA           = 16;
const uint16_t REG_PB_BAR          = 17;
const uint16_t REG_PB_SCALE_MIN    = 18;
const uint16_t REG_PB_SCALE_MAX    = 19;
const uint16_t REG_PB_LOOP_FAULT   = 20;

const uint16_t REG_T4              = 21;
const uint16_t REG_PWM_DUTY        = 22;
const uint16_t REG_PID_OUT_X10     = 23;
const uint16_t REG_PID_SETPOINT    = 24;

const uint16_t REG_PID_KP          = 25;
const uint16_t REG_PID_KI          = 26;
const uint16_t REG_PID_KD          = 27;
const uint16_t REG_START_DELAY_S   = 28;
const uint16_t REG_ALM_CODE_FIRST  = 29;
const uint16_t REG_ALM_BYPASS      = 30;
const uint16_t REG_ALM_MUTE_ALL    = 49;

// Alarms (NO bits)
const uint16_t REG_ALM_EMERG       = 31;
const uint16_t REG_ALM_VFD         = 32;
const uint16_t REG_ALM_PS_HIGH     = 33;
const uint16_t REG_ALM_PS_LOW      = 34;

const uint16_t REG_ALM_PA_LOW      = 35;
const uint16_t REG_ALM_PA_HIGH     = 36;
const uint16_t REG_ALM_PB_LOW      = 37;
const uint16_t REG_ALM_PB_HIGH     = 38;

const uint16_t REG_ALM_T1_LOW      = 39;
const uint16_t REG_ALM_T1_HIGH     = 40;
const uint16_t REG_ALM_T2_LOW      = 41;
const uint16_t REG_ALM_T2_HIGH     = 42;
const uint16_t REG_ALM_T3_LOW      = 43;
const uint16_t REG_ALM_T3_HIGH     = 44;
const uint16_t REG_ALM_T4_LOW      = 45;
const uint16_t REG_ALM_T4_HIGH     = 46;

const uint16_t REG_ALM_PA_LOOP     = 47;
const uint16_t REG_ALM_PB_LOOP     = 48;

// Alarm config
const uint16_t REG_PA_ALM_MIN      = 50;
const uint16_t REG_PA_ALM_MAX      = 51;
const uint16_t REG_PA_ALM_DELAY_S  = 52;

const uint16_t REG_PB_ALM_MIN      = 53;
const uint16_t REG_PB_ALM_MAX      = 54;
const uint16_t REG_PB_ALM_DELAY_S  = 55;

const uint16_t REG_T1_MIN          = 56;
const uint16_t REG_T1_MAX          = 57;
const uint16_t REG_T1_DELAY_S      = 58;

const uint16_t REG_T2_MIN          = 59;
const uint16_t REG_T2_MAX          = 60;
const uint16_t REG_T2_DELAY_S      = 61;

const uint16_t REG_T3_MIN          = 62;
const uint16_t REG_T3_MAX          = 63;
const uint16_t REG_T3_DELAY_S      = 64;

const uint16_t REG_T4_MIN          = 65;
const uint16_t REG_T4_MAX          = 66;
const uint16_t REG_T4_DELAY_S      = 67;

// Runtime & WDT
const uint16_t REG_RUNSEC_LO       = 70;
const uint16_t REG_RUNSEC_HI       = 71;
const uint16_t REG_RUNSEC_RESET    = 72;
const uint16_t REG_WDT_TIMEOUT_S   = 73;

// PID extras
const uint16_t REG_PID_OUT_MIN     = 74;
const uint16_t REG_PID_OUT_MAX     = 75;
const uint16_t REG_PWM_FREQ        = 76;
const uint16_t REG_PWM_RES         = 77;
const uint16_t REG_PID_SAMPLE_MS   = 78;
const uint16_t REG_PID_MODE        = 79;
const uint16_t REG_MANUAL_PWM_X10  = 80;

// ========== NUEVOS REGISTROS v59: GAS COOLER & VEE ==========
const uint16_t REG_GAS_COOLER_STATE     = 81;  // R: Estado GAS COOLER (1=ON)
const uint16_t REG_VEE_STATE           = 82;  // R: Estado VEE (1=ON)
const uint16_t REG_GAS_COOLER_T_ENTRY_MAX = 83; // R/W: T entrada máxima (x0.1 °C)
const uint16_t REG_GAS_COOLER_T_ENTRY_MIN = 84; // R/W: T entrada mínima (x0.1 °C)
const uint16_t REG_GAS_COOLER_SC_DESIRED = 85;  // R/W: Subenfriamiento deseado (x0.1 °C)
const uint16_t REG_PA_SAT_TEMP         = 86;  // R: Temp saturación calculada (x0.1 °C)
const uint16_t REG_SUBCOOLING_REAL     = 87;  // R: Subenfriamiento real (x0.1 °C)

const uint16_t MODBUS_MAX_HREG = 88; // 0..87

// ===================== Forward decl =====================
void startAP();
void loadWifiConfig();
void saveWifiConfig(const String& ssid, const String& pass);
void connectSTA(unsigned long timeoutMs=10000);
void syncTimeIfPossible();

void updateSensors();
void updatePressures();
void updateNtcs();
void updateLogic();
void updatePid();
void updateAlarms();
void updateGasCoolerAndVEE();

void readPressureChannel(int pin, float &v, float &v_f, float &mA, float &mA_f, uint16_t &mAx1000,
                         float &bar, int16_t &barx10,
                         int16_t scaleMinBarX10, int16_t scaleMaxBarX10,
                         bool &fault, bool &fault_prev, uint8_t &faultCount,
                         const char* tag);

void readNtcChannel(int pin, float &tempC, float &tempC_f, int16_t &tempX10);

void handleModbusTCP();
uint16_t readHoldingRegister(uint16_t addr);
bool writeHoldingRegister(uint16_t addr, uint16_t value, uint8_t &exCode);

void processModbusPDU(WiFiClient &client, uint16_t transId, uint8_t unitId, const uint8_t* pdu, uint16_t pduLen);
void sendModbusException(WiFiClient &client, uint16_t transId, uint8_t unitId, uint8_t func, uint8_t exCode);

// Web
String htmlHeader(const String& title);
String htmlFooter();
String htmlMenu();
String ledSpan(const String& id, const String& colorClass);

void handleRoot();
void handleWifi();
void handleWifiSave();
void handleConfig();
void handleSet();
void handleApi();
void handleApiRegs();
void handleInfo();
void handleAlarms();
void handleNotFound();

// ===================== TIME =====================
void syncTimeIfPossible() {
  if (WiFi.status() != WL_CONNECTED) {
    logTS("NTP: sin STA conectado (hora -> uptime).");
    return;
  }
  configTime(0, 0, "pool.ntp.org", "time.google.com", "time.cloudflare.com");
  logTS("NTP: solicitando hora...");
  for (int i=0; i<20; i++) {
    time_t now;
    time(&now);
    if (now > 1700000000) {
      logTS(String("NTP OK: ") + tsNow());
      return;
    }
    delay(200);
  }
  logTS("NTP: timeout (hora -> uptime).");
}

// ===================== PWM (LEDC) =====================
static bool pwmOk = false;

static void pwmInit(uint16_t freqHz, uint16_t resBits) {
  if (resBits < 1) resBits = 1;
  if (resBits > 20) resBits = 20;

  pwmOk = ledcAttach((uint8_t)PWM_PIN, (uint32_t)freqHz, (uint8_t)resBits);
  if (!pwmOk) logTS("ERROR: ledcAttach() fallo");
  else        logTS(String("PWM OK: pin=") + PWM_PIN + " freq=" + freqHz + " res=" + resBits);

  ledcWrite((uint8_t)PWM_PIN, 0);
}

static uint32_t pwmMaxDuty() {
  if (pwmResBits >= 31) return 0xFFFFFFFFu;
  return (1u << pwmResBits) - 1u;
}

static void pwmSetDuty(uint32_t duty) {
  uint32_t maxD = pwmMaxDuty();
  if (duty > maxD) duty = maxD;
  pwmDuty = duty;
  if (pwmOk) ledcWrite((uint8_t)PWM_PIN, duty);
}

// ===================== WDT =====================
static bool wdtInited = false;

static void wdtInitOrReconfig() {
  esp_task_wdt_config_t cfg = {
    .timeout_ms = (uint32_t)wdtTimeoutS * 1000u,
    .idle_core_mask = (uint32_t)((1 << portNUM_PROCESSORS) - 1),
    .trigger_panic = true
  };

  if (!wdtInited) {
    esp_err_t e = esp_task_wdt_init(&cfg);
    if (e == ESP_OK || e == ESP_ERR_INVALID_STATE) {
      esp_task_wdt_add(NULL);
      wdtInited = true;
      logTS(String("WDT OK: ") + wdtTimeoutS + "s");
    } else {
      logTS(String("WDT ERROR: ") + (int)e);
    }
  } else {
    esp_err_t e = esp_task_wdt_reconfigure(&cfg);
    if (e == ESP_OK) logTS(String("WDT reconfig OK: ") + wdtTimeoutS + "s");
    else             logTS(String("WDT reconfig ERROR: ") + (int)e);
  }
}

// ===================== WIFI =====================
void startAP() {
  bool ok = WiFi.softAP(AP_SSID, AP_PASS);
  if (ok) logTS(String("AP: ") + AP_SSID + "  IP: " + WiFi.softAPIP().toString());
  else    logTS("ERROR AP");
}

void loadWifiConfig() {
  sta_ssid = prefs.getString("ssid", "");
  sta_pass = prefs.getString("pass", "");
  if (sta_ssid.length() > 0) logTS(String("STA guardada: ") + sta_ssid);
  else                       logTS("Sin STA guardada");
}

void saveWifiConfig(const String& ssid, const String& pass) {
  prefs.putString("ssid", ssid);
  prefs.putString("pass", pass);
  sta_ssid = ssid;
  sta_pass = pass;
}

void connectSTA(unsigned long timeoutMs) {
  if (sta_ssid.length() == 0) return;
  WiFi.begin(sta_ssid.c_str(), sta_pass.c_str());

  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && (millis() - t0) < timeoutMs) delay(300);

  if (WiFi.status() == WL_CONNECTED) logTS(String("STA OK: ") + sta_ssid + "  IP: " + WiFi.localIP().toString());
  else                               logTS("STA timeout");
}

// ===================== NVS config =====================
static void loadConfig() {
  almBypass = (prefs.getUChar("alm_byp", 0) != 0);
  almMuteAll = (prefs.getUChar("alm_mute", 0) != 0);
  pA_scaleMinBarX10 = (int16_t)prefs.getShort("pa_smin", pA_scaleMinBarX10);
  pA_scaleMaxBarX10 = (int16_t)prefs.getShort("pa_smax", pA_scaleMaxBarX10);
  pB_scaleMinBarX10 = (int16_t)prefs.getShort("pb_smin", pB_scaleMinBarX10);
  pB_scaleMaxBarX10 = (int16_t)prefs.getShort("pb_smax", pB_scaleMaxBarX10);

  paAlarmMinBarX10 = (int16_t)prefs.getShort("pa_amin", paAlarmMinBarX10);
  paAlarmMaxBarX10 = (int16_t)prefs.getShort("pa_amax", paAlarmMaxBarX10);
  pbAlarmMinBarX10 = (int16_t)prefs.getShort("pb_amin", pbAlarmMinBarX10);
  pbAlarmMaxBarX10 = (int16_t)prefs.getShort("pb_amax", pbAlarmMaxBarX10);

  paAlarmDelayS = prefs.getUShort("pa_adel", paAlarmDelayS);
  pbAlarmDelayS = prefs.getUShort("pb_adel", pbAlarmDelayS);

  t1MinX10 = (int16_t)prefs.getShort("t1min", t1MinX10);
  t1MaxX10 = (int16_t)prefs.getShort("t1max", t1MaxX10);
  t2MinX10 = (int16_t)prefs.getShort("t2min", t2MinX10);
  t2MaxX10 = (int16_t)prefs.getShort("t2max", t2MaxX10);
  t3MinX10 = (int16_t)prefs.getShort("t3min", t3MinX10);
  t3MaxX10 = (int16_t)prefs.getShort("t3max", t3MaxX10);
  t4MinX10 = (int16_t)prefs.getShort("t4min", t4MinX10);
  t4MaxX10 = (int16_t)prefs.getShort("t4max", t4MaxX10);

  t1AlarmDelayS = prefs.getUShort("t1del", t1AlarmDelayS);
  t2AlarmDelayS = prefs.getUShort("t2del", t2AlarmDelayS);
  t3AlarmDelayS = prefs.getUShort("t3del", t3AlarmDelayS);
  t4AlarmDelayS = prefs.getUShort("t4del", t4AlarmDelayS);

  startDelayS = prefs.getUShort("sdel", startDelayS);

  pidMode = prefs.getUShort("pidm", pidMode);
  pidSetpointBarX10 = prefs.getUShort("sp", pidSetpointBarX10);
  pidKpX100 = prefs.getUShort("kp", pidKpX100);
  pidKiX1000 = prefs.getUShort("ki", pidKiX1000);
  pidKdX100 = prefs.getUShort("kd", pidKdX100);

  pidOutMinX10 = prefs.getUShort("omin", pidOutMinX10);
  pidOutMaxX10 = prefs.getUShort("omax", pidOutMaxX10);
  pidSampleMs  = prefs.getUShort("psmp", pidSampleMs);

  pwmFreqHz = prefs.getUShort("pwmf", pwmFreqHz);
  pwmResBits = prefs.getUShort("pwmr", pwmResBits);

  manualPwmX10 = prefs.getUShort("manp", manualPwmX10);

  wdtTimeoutS = prefs.getUShort("wdts", wdtTimeoutS);

  // Nuevas configuraciones v59
  gasCooler_T_entry_max_X10 = (int16_t)prefs.getShort("gc_tmax", gasCooler_T_entry_max_X10);
  gasCooler_T_entry_min_X10 = (int16_t)prefs.getShort("gc_tmin", gasCooler_T_entry_min_X10);
  gasCooler_SC_desired_X10 = (int16_t)prefs.getShort("gc_sc", gasCooler_SC_desired_X10);

  runSeconds = prefs.getUInt("rsec", 0);
}

static void saveConfigKey(const char* key, int32_t v) {
  prefs.putInt(key, v);
}

// ===================== Setup =====================
void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println();
  logTS("Arrancando... INDUSTRIAL059_R744_GASCOOLER_VEE_CONTROL");
  logTS(String("BUILD: ") + BUILD_STAMP);

  setenv("TZ", "CET-1CEST,M3.5.0/2,M10.5.0/3", 1);
  tzset();

  // Inputs
  pinMode(DI_PS_HIGH, INPUT_PULLUP);
  pinMode(DI_PS_LOW, INPUT_PULLUP);
  pinMode(DI_VFD_ALM, INPUT_PULLUP);
  pinMode(DI_EMERG, INPUT_PULLUP);
  pinMode(DI_MAIN_ON, INPUT_PULLUP);
  pinMode(DI_RUN_TOG, INPUT_PULLUP);

  // Outputs
  pinMode(DO_RUN, OUTPUT);
  pinMode(DO_ALM, OUTPUT);
  pinMode(DO_VEE, OUTPUT);
  pinMode(DO_GAS_COOLER, OUTPUT);
  digitalWrite(DO_RUN, LOW);
  digitalWrite(DO_ALM, LOW);
  digitalWrite(DO_VEE, LOW);
  digitalWrite(DO_GAS_COOLER, LOW);

  // ADC
  analogReadResolution(12);
  pinMode(PA_PIN, INPUT);
  pinMode(PB_PIN, INPUT);
  pinMode(NTC1_PIN, INPUT);
  pinMode(NTC2_PIN, INPUT);
  pinMode(NTC3_PIN, INPUT);
  pinMode(NTC4_PIN, INPUT);

  analogSetPinAttenuation(PA_PIN, ADC_11db);
  analogSetPinAttenuation(PB_PIN, ADC_11db);
  analogSetPinAttenuation(NTC1_PIN, ADC_11db);
  analogSetPinAttenuation(NTC2_PIN, ADC_11db);
  analogSetPinAttenuation(NTC3_PIN, ADC_11db);
  analogSetPinAttenuation(NTC4_PIN, ADC_11db);

  // NVS
  prefs.begin("r744", false);
  loadWifiConfig();
  loadConfig();

  // WiFi
  WiFi.persistent(false);
  WiFi.mode(WIFI_AP_STA);
  startAP();
  if (sta_ssid.length() > 0) {
    logTS("Intentando conectar STA...");
    connectSTA(12000);
  }
  syncTimeIfPossible();

  // PWM + WDT
  pwmInit(pwmFreqHz, pwmResBits);
  wdtInitOrReconfig();

  // TripTimer delays
  ttPaLow.setDelayMs((uint32_t)paAlarmDelayS * 1000u);
  ttPaHigh.setDelayMs((uint32_t)paAlarmDelayS * 1000u);
  ttPbLow.setDelayMs((uint32_t)pbAlarmDelayS * 1000u);
  ttPbHigh.setDelayMs((uint32_t)pbAlarmDelayS * 1000u);

  ttT1Low.setDelayMs((uint32_t)t1AlarmDelayS * 1000u);
  ttT1High.setDelayMs((uint32_t)t1AlarmDelayS * 1000u);
  ttT2Low.setDelayMs((uint32_t)t2AlarmDelayS * 1000u);
  ttT2High.setDelayMs((uint32_t)t2AlarmDelayS * 1000u);
  ttT3Low.setDelayMs((uint32_t)t3AlarmDelayS * 1000u);
  ttT3High.setDelayMs((uint32_t)t3AlarmDelayS * 1000u);
  ttT4Low.setDelayMs((uint32_t)t4AlarmDelayS * 1000u);
  ttT4High.setDelayMs((uint32_t)t4AlarmDelayS * 1000u);

  // Web routes
  server.on("/", HTTP_GET, handleRoot);
  server.on("/wifi", HTTP_GET, handleWifi);
  server.on("/wifi", HTTP_POST, handleWifiSave);
  server.on("/config", HTTP_GET, handleConfig);
  server.on("/set", HTTP_POST, handleSet);
  server.on("/api", HTTP_GET, handleApi);
  server.on("/api_regs", HTTP_GET, handleApiRegs);
  server.on("/info", HTTP_GET, handleInfo);
  server.on("/alarms", HTTP_GET, handleAlarms);
  server.onNotFound(handleNotFound);
  server.begin();
  logTS(String("HTTP OK. AP IP: ") + WiFi.softAPIP().toString());

  modbusServer.begin();
  logTS("Modbus TCP OK. Puerto 502.");

  // Prime
  updateSensors();
  updateLogic();
  updatePid();
  updateAlarms();
  updateGasCoolerAndVEE();
}

// ===================== Loop =====================
void loop() {
  // ========== COMPROBACIÓN PIN16 (INTERRUPTOR GENERAL) ==========
  if (digitalRead(DI_MAIN_ON) == HIGH) {
    digitalWrite(DO_RUN, LOW);
    digitalWrite(DO_ALM, LOW);
    digitalWrite(DO_VEE, LOW);
    digitalWrite(DO_GAS_COOLER, LOW);
    pwmSetDuty(0);
    
    logTS("SISTEMA APAGADO (PIN16=OFF). Esperando encendido...");
    while (digitalRead(DI_MAIN_ON) == HIGH) {
      delay(100);
    }
    logTS("SISTEMA ENCENDIDO (PIN16=ON). Reanudando...");
    delay(100);
  }
  // ========== FIN COMPROBACIÓN PIN16 ==========

  const uint32_t now = millis();

  if (now - lastSensorMs >= SENSOR_PERIOD_MS) {
    lastSensorMs = now;
    updateSensors();
  }

  if (now - lastLogicMs >= LOGIC_PERIOD_MS) {
    lastLogicMs = now;
    updateLogic();
    updateAlarms();
    updateGasCoolerAndVEE(); // NUEVO: Control GAS COOLER y VEE
  }

  if (now - lastPidMs >= pidSampleMs) {
    lastPidMs = now;
    updatePid();
  }

  // Run-time accumulation
  if (runActive) {
    if (lastRunAccMs == 0) lastRunAccMs = now;
    if (now - lastRunAccMs >= 1000) {
      runSeconds += (now - lastRunAccMs) / 1000;
      lastRunAccMs = now;
    }
  } else {
    lastRunAccMs = 0;
  }

  // Persist runtime
  if (now - lastPersistMs >= 30000) {
    lastPersistMs = now;
    prefs.putUInt("rsec", runSeconds);
  }

  server.handleClient();
  handleModbusTCP();

  // WDT
  if (wdtInited) {
    esp_task_wdt_reset();
    delay(1);
  }
}

// ===================== Sensors =====================
void updateSensors() {
  updatePressures();
  updateNtcs();
}

void readPressureChannel(int pin, float &v, float &v_f, float &mA, float &mA_f, uint16_t &mAx1000,
                         float &bar, int16_t &barx10,
                         int16_t scaleMinBarX10, int16_t scaleMaxBarX10,
                         bool &fault, bool &fault_prev, uint8_t &faultCount,
                         const char* tag) {
  int mv = adcReadMilliVoltsAvg(pin, 8);
  if (mv < 0) mv = 0;

  v = (float)mv / 1000.0f;
  v_f = (v_f == 0.0f) ? v : ema(v_f, v, EMA_ALPHA_P);

  mA = (SHUNT_OHM > 0.0f) ? (v_f / SHUNT_OHM) * 1000.0f : 0.0f;
  if (mA < 0.0f) mA = 0.0f;
  mA_f = (mA_f == 0.0f) ? mA : ema(mA_f, mA, EMA_ALPHA_P);

  int32_t tmp = (int32_t)lroundf(mA_f * 1000.0f);
  if (tmp < 0) tmp = 0;
  if (tmp > 65535) tmp = 65535;
  mAx1000 = (uint16_t)tmp;

  bool faultCandidate = (mA_f < FAULT_LOW_MA) || (mA_f > FAULT_HIGH_MA);
  if (faultCandidate) {
    if (faultCount < 255) faultCount++;
  } else {
    faultCount = 0;
  }
  fault_prev = fault;
  fault = (faultCount >= FAULT_DEBOUNCE);

  if (fault && !fault_prev) logTS(String("Fault lazo ") + tag);

  if (fault) {
    bar = 0.0f;
    barx10 = 0;
    return;
  }

  float minBar = (float)scaleMinBarX10 / 10.0f;
  float maxBar = (float)scaleMaxBarX10 / 10.0f;

  float ratio = (mA_f - 4.0f) / 16.0f;
  bar = minBar + ratio * (maxBar - minBar);

  float bx10 = bar * 10.0f;
  if (bx10 > 32767.0f) bx10 = 32767.0f;
  if (bx10 < -32768.0f) bx10 = -32768.0f;
  barx10 = (int16_t)lroundf(bx10);
}

void updatePressures() {
  readPressureChannel(PA_PIN, pA_v, pA_v_f, pA_mA, pA_mA_f, pA_mAx1000, pA_bar, pA_barx10,
                      pA_scaleMinBarX10, pA_scaleMaxBarX10,
                      pA_loopFault, pA_loopFault_prev, pA_faultCount, "PA");

  readPressureChannel(PB_PIN, pB_v, pB_v_f, pB_mA, pB_mA_f, pB_mAx1000, pB_bar, pB_barx10,
                      pB_scaleMinBarX10, pB_scaleMaxBarX10,
                      pB_loopFault, pB_loopFault_prev, pB_faultCount, "PB");
}

void readNtcChannel(int pin, float &tempC, float &tempC_f, int16_t &tempX10) {
  int raw = adcReadAvg(pin, 10);
  if (raw < 1) raw = 1;
  if (raw > 4094) raw = 4094;

  const float R_FIXED = 10000.0f;
  float ratio = (float)raw / (4095.0f - (float)raw);
  float rNtc  = R_FIXED * ratio;

  const float BETA = 3950.0f;
  const float T0 = 298.15f;
  const float R0 = 10000.0f;

  float lnRR0 = log(rNtc / R0);
  float invT  = (1.0f / T0) + (1.0f / BETA) * lnRR0;
  float tempK = 1.0f / invT;
  float tC = tempK - 273.15f;

  tempC = tC;
  tempC_f = (tempC_f == 0.0f) ? tempC : ema(tempC_f, tempC, EMA_ALPHA_T);
  tempX10 = (int16_t)lroundf(tempC_f * 10.0f);
}

void updateNtcs() {
  readNtcChannel(NTC1_PIN, t1C, t1C_f, t1X10);
  readNtcChannel(NTC2_PIN, t2C, t2C_f, t2X10);
  readNtcChannel(NTC3_PIN, t3C, t3C_f, t3X10);
  readNtcChannel(NTC4_PIN, t4C, t4C_f, t4X10);
}

// ===================== GAS COOLER y VEE Control =====================
void updateGasCoolerAndVEE() {
  // VEE: ON cuando el sistema está en marcha
  veeActive = runActive;
  digitalWrite(DO_VEE, veeActive ? HIGH : LOW);
  
  // GAS COOLER: control inteligente
  if (!runActive) {
    gasCoolerActive = false;
    digitalWrite(DO_GAS_COOLER, LOW);
    return;
  }
  
  // Calcular temperatura de saturación R744
  pa_sat_temp_C = calculateR744SaturationTemp(pA_bar);
  
  // Calcular subenfriamiento real
  // Subenfriamiento = Tsat - T_líquido (después intercambiador)
  // Nota: Subenfriamiento positivo significa líquido más frío que Tsat
  subcooling_real_C = pa_sat_temp_C - t2C_f;  // t2C_f = temperatura después intercambiador
  
  // Convertir umbrales a °C
  float T_entry_max_C = (float)gasCooler_T_entry_max_X10 / 10.0f;
  float T_entry_min_C = (float)gasCooler_T_entry_min_X10 / 10.0f;
  float SC_desired_C = (float)gasCooler_SC_desired_X10 / 10.0f;
  
  // Temperatura entrada (antes intercambiador) = t4C_f
  float T_entry_C = t4C_f;
  
  // Lógica de control priorizada
  if (T_entry_C > T_entry_max_C) {
    // Temperatura entrada muy alta (>20°C por defecto)
    gasCoolerActive = true;
  } else if (T_entry_C < T_entry_min_C) {
    // Temperatura entrada muy baja (<15°C por defecto)
    gasCoolerActive = false;
  } else if (subcooling_real_C < SC_desired_C) {
    // Subenfriamiento insuficiente (<5°C por defecto)
    // Nota: subcooling_real_C más bajo = menos subenfriamiento
    gasCoolerActive = true;
  } else {
    // Condiciones adecuadas
    gasCoolerActive = false;
  }
  
  // Aplicar salida GAS COOLER
  digitalWrite(DO_GAS_COOLER, gasCoolerActive ? HIGH : LOW);
}

// ===================== Logic / RUN =====================
static int lastButton17 = HIGH;
static int lastButton17Stable = HIGH;
static uint32_t lastDebounce17 = 0;
static const uint32_t DEBOUNCE_MS = 50;

void updateLogic() {
  const bool rawMainActive = (digitalRead(DI_MAIN_ON) == LOW);
  const int  rawTogLevel   = digitalRead(DI_RUN_TOG);
  const bool rawTogActive  = (rawTogLevel == LOW);

  mainOn = rawMainActive;

  if (!mainOn) {
    cmdRun = false;
    runActive = false;
    startDelayActive = false;
  }

  const uint32_t now = millis();
  if (rawTogLevel != lastButton17) {
    lastDebounce17 = now;
    lastButton17 = rawTogLevel;
  }
  if ((now - lastDebounce17) > DEBOUNCE_MS) {
    if (rawTogLevel == LOW && lastButton17Stable == HIGH) {
      if (mainOn) { cmdRun = !cmdRun; }
    }
    lastButton17Stable = rawTogLevel;
  }

  if (mainOn && cmdRun && !startDelayActive && !runActive) {
    startDelayActive = true;
    startDelayStartMs = now;
  }

  if (startDelayActive) {
    const uint32_t elapsed = now - startDelayStartMs;
    if (elapsed >= (uint32_t)startDelayS * 1000UL) {
      runActive = true;
      startDelayActive = false;
    }
  } else {
    if (!mainOn || !cmdRun) {
      runActive = false;
    }
  }

  const bool alarmsBlockRun = (!almBypass) && alarmGeneral;
  if (alarmsBlockRun) {
    runActive = false;
    startDelayActive = false;
  }

  digitalWrite(DO_RUN, runActive ? HIGH : LOW);
  digitalWrite(DO_ALM, alarmGeneral ? HIGH : LOW);

  if (!runActive) pwmSetDuty(0);
}

// ===================== Alarms =====================
static void computeFirstAlarmCode() {
  alarmCodeFirst = 0;

  if (almEmergency) { alarmCodeFirst = REG_ALM_EMERG; return; }
  if (almVfd)       { alarmCodeFirst = REG_ALM_VFD; return; }
  if (almPsHigh)    { alarmCodeFirst = REG_ALM_PS_HIGH; return; }
  if (almPsLow)     { alarmCodeFirst = REG_ALM_PS_LOW; return; }

  if (almPaLoop)    { alarmCodeFirst = REG_ALM_PA_LOOP; return; }
  if (almPbLoop)    { alarmCodeFirst = REG_ALM_PB_LOOP; return; }

  if (almPaLow)     { alarmCodeFirst = REG_ALM_PA_LOW; return; }
  if (almPaHigh)    { alarmCodeFirst = REG_ALM_PA_HIGH; return; }
  if (almPbLow)     { alarmCodeFirst = REG_ALM_PB_LOW; return; }
  if (almPbHigh)    { alarmCodeFirst = REG_ALM_PB_HIGH; return; }

  if (almT1Low)     { alarmCodeFirst = REG_ALM_T1_LOW; return; }
  if (almT1High)    { alarmCodeFirst = REG_ALM_T1_HIGH; return; }
  if (almT2Low)     { alarmCodeFirst = REG_ALM_T2_LOW; return; }
  if (almT2High)    { alarmCodeFirst = REG_ALM_T2_HIGH; return; }
  if (almT3Low)     { alarmCodeFirst = REG_ALM_T3_LOW; return; }
  if (almT3High)    { alarmCodeFirst = REG_ALM_T3_HIGH; return; }
  if (almT4Low)     { alarmCodeFirst = REG_ALM_T4_LOW; return; }
  if (almT4High)    { alarmCodeFirst = REG_ALM_T4_HIGH; return; }
}

void updateAlarms() {
  uint32_t now = millis();

  almEmergency = (digitalRead(DI_EMERG) == HIGH);
  almVfd       = (digitalRead(DI_VFD_ALM) == HIGH);
  almPsHigh    = (digitalRead(DI_PS_HIGH) == HIGH);
  almPsLow     = (digitalRead(DI_PS_LOW) == HIGH);

  almPaLoop    = pA_loopFault;
  almPbLoop    = pB_loopFault;

  ttPaLow.setDelayMs((uint32_t)paAlarmDelayS * 1000u);
  ttPaHigh.setDelayMs((uint32_t)paAlarmDelayS * 1000u);
  ttPbLow.setDelayMs((uint32_t)pbAlarmDelayS * 1000u);
  ttPbHigh.setDelayMs((uint32_t)pbAlarmDelayS * 1000u);

  ttT1Low.setDelayMs((uint32_t)t1AlarmDelayS * 1000u);
  ttT1High.setDelayMs((uint32_t)t1AlarmDelayS * 1000u);
  ttT2Low.setDelayMs((uint32_t)t2AlarmDelayS * 1000u);
  ttT2High.setDelayMs((uint32_t)t2AlarmDelayS * 1000u);
  ttT3Low.setDelayMs((uint32_t)t3AlarmDelayS * 1000u);
  ttT3High.setDelayMs((uint32_t)t3AlarmDelayS * 1000u);
  ttT4Low.setDelayMs((uint32_t)t4AlarmDelayS * 1000u);
  ttT4High.setDelayMs((uint32_t)t4AlarmDelayS * 1000u);

  almPaLow  = ttPaLow.update(!almPaLoop && (pA_barx10 < paAlarmMinBarX10), now);
  almPaHigh = ttPaHigh.update(!almPaLoop && (pA_barx10 > paAlarmMaxBarX10), now);

  almPbLow  = ttPbLow.update(!almPbLoop && (pB_barx10 < pbAlarmMinBarX10), now);
  almPbHigh = ttPbHigh.update(!almPbLoop && (pB_barx10 > pbAlarmMaxBarX10), now);

  almT1Low  = ttT1Low.update(t1X10 < t1MinX10, now);
  almT1High = ttT1High.update(t1X10 > t1MaxX10, now);

  almT2Low  = ttT2Low.update(t2X10 < t2MinX10, now);
  almT2High = ttT2High.update(t2X10 > t2MaxX10, now);

  almT3Low  = ttT3Low.update(t3X10 < t3MinX10, now);
  almT3High = ttT3High.update(t3X10 > t3MaxX10, now);

  almT4Low  = ttT4Low.update(t4X10 < t4MinX10, now);
  almT4High = ttT4High.update(t4X10 > t4MaxX10, now);

  if (almMuteAll) {
    almEmergency=false; almVfd=false; almPsHigh=false; almPsLow=false;
    almPaLow=false; almPaHigh=false; almPbLow=false; almPbHigh=false;
    almT1Low=false; almT1High=false; almT2Low=false; almT2High=false;
    almT3Low=false; almT3High=false; almT4Low=false; almT4High=false;
    almPaLoop=false; almPbLoop=false;
  }

  alarmGeneral = almEmergency || almVfd || almPsHigh || almPsLow ||
                 almPaLoop || almPbLoop ||
                 almPaLow || almPaHigh || almPbLow || almPbHigh ||
                 almT1Low || almT1High || almT2Low || almT2High ||
                 almT3Low || almT3High || almT4Low || almT4High;

  if (!almMuteAll) computeFirstAlarmCode();
}

// ===================== PID =====================
static float clampf(float v, float a, float b) { return (v < a) ? a : (v > b) ? b : v; }

void updatePid() {
  if (!runActive) {
    pid_i = 0.0f;
    pid_prevErr = 0.0f;
    pid_prevPV = (float)pB_barx10 / 10.0f;
    pidOutX10 = 0;
    pwmSetDuty(0);
    return;
  }

  if (pidMode == 0) {
    uint16_t outx10 = manualPwmX10;
    if (outx10 > 1000) outx10 = 1000;
    pidOutX10 = outx10;

    float pct = (float)pidOutX10 / 1000.0f;
    uint32_t duty = (uint32_t)lroundf(pct * (float)pwmMaxDuty());
    pwmSetDuty(duty);
    return;
  }

  const float sp = (float)pidSetpointBarX10 / 10.0f;
  const float pv = (float)pB_barx10 / 10.0f;
  const float err = sp - pv;

  const float dt = (float)pidSampleMs / 1000.0f;
  const float kp = (float)pidKpX100 / 100.0f;
  const float ki = (float)pidKiX1000 / 1000.0f;
  const float kd = (float)pidKdX100 / 100.0f;

  pid_i += err * dt;

  float dErr = (dt > 0.0f) ? (err - pid_prevErr) / dt : 0.0f;

  float out = kp * err + ki * pid_i + kd * dErr;

  float outMin = (float)pidOutMinX10 / 10.0f;
  float outMax = (float)pidOutMaxX10 / 10.0f;
  out = clampf(out, outMin, outMax);

  if ((out == outMin && err < 0) || (out == outMax && err > 0)) {
    pid_i *= 0.98f;
  }

  float outPct = clampf(out, 0.0f, 100.0f);
  pidOutX10 = (uint16_t)lroundf(outPct * 10.0f);

  float pct = outPct / 100.0f;
  uint32_t duty = (uint32_t)lroundf(pct * (float)pwmMaxDuty());
  pwmSetDuty(duty);

  pid_prevErr = err;
  pid_prevPV = pv;
}

// ===================== MODBUS =====================
static void writeMBAP(WiFiClient &c, uint16_t transId, uint16_t len, uint8_t unitId) {
  uint8_t h[7];
  h[0]=highByte(transId); h[1]=lowByte(transId);
  h[2]=0; h[3]=0;
  h[4]=highByte(len); h[5]=lowByte(len);
  h[6]=unitId;
  c.write(h, 7);
}

void sendModbusException(WiFiClient &client, uint16_t transId, uint8_t unitId, uint8_t func, uint8_t exCode) {
  uint16_t len = 1 + 2;
  writeMBAP(client, transId, len, unitId);
  uint8_t pdu[2] = { (uint8_t)(func | 0x80), exCode };
  client.write(pdu, 2);
}

uint16_t readHoldingRegister(uint16_t addr) {
  switch (addr) {
    case REG_DI_MAIN_ON:     return mainOn ? 1 : 0;
    case REG_CMD_RUN:        return cmdRun ? 1 : 0;
    case REG_DI_VFD_ALM:     return (digitalRead(DI_VFD_ALM)==LOW) ? 1 : 0;
    case REG_DI_EMERG:       return (digitalRead(DI_EMERG)==LOW) ? 1 : 0;
    case REG_DI_PS_LOW:      return (digitalRead(DI_PS_LOW)==LOW) ? 1 : 0;
    case REG_DI_PS_HIGH:     return (digitalRead(DI_PS_HIGH)==LOW) ? 1 : 0;
    case REG_DO_RUN:         return runActive ? 1 : 0;
    case REG_T1:             return (uint16_t)(int16_t)t1X10;
    case REG_DO_ALM:         return alarmGeneral ? 1 : 0;
    case REG_T2:             return (uint16_t)(int16_t)t2X10;
    case REG_T3:             return (uint16_t)(int16_t)t3X10;

    case REG_PA_MA:          return pA_mAx1000;
    case REG_PA_BAR:         return (uint16_t)(int16_t)pA_barx10;
    case REG_PA_SCALE_MIN:   return (uint16_t)pA_scaleMinBarX10;
    case REG_PA_SCALE_MAX:   return (uint16_t)pA_scaleMaxBarX10;
    case REG_PA_LOOP_FAULT:  return pA_loopFault ? 1 : 0;

    case REG_PB_MA:          return pB_mAx1000;
    case REG_PB_BAR:         return (uint16_t)(int16_t)pB_barx10;
    case REG_PB_SCALE_MIN:   return (uint16_t)pB_scaleMinBarX10;
    case REG_PB_SCALE_MAX:   return (uint16_t)pB_scaleMaxBarX10;
    case REG_PB_LOOP_FAULT:  return pB_loopFault ? 1 : 0;

    case REG_T4:             return (uint16_t)(int16_t)t4X10;
    case REG_PWM_DUTY:       return (uint16_t)(pwmDuty & 0xFFFFu);
    case REG_PID_OUT_X10:    return pidOutX10;
    case REG_PID_SETPOINT:   return pidSetpointBarX10;

    case REG_PID_KP:         return pidKpX100;
    case REG_PID_KI:         return pidKiX1000;
    case REG_PID_KD:         return pidKdX100;
    case REG_START_DELAY_S:  return startDelayS;
    case REG_ALM_CODE_FIRST: return alarmCodeFirst;

    case REG_ALM_BYPASS:     return almBypass ? 1 : 0;
    case REG_ALM_EMERG:      return almEmergency ? 1 : 0;
    case REG_ALM_VFD:        return almVfd ? 1 : 0;
    case REG_ALM_PS_HIGH:    return almPsHigh ? 1 : 0;
    case REG_ALM_PS_LOW:     return almPsLow ? 1 : 0;

    case REG_ALM_PA_LOW:     return almPaLow ? 1 : 0;
    case REG_ALM_PA_HIGH:    return almPaHigh ? 1 : 0;
    case REG_ALM_PB_LOW:     return almPbLow ? 1 : 0;
    case REG_ALM_PB_HIGH:    return almPbHigh ? 1 : 0;

    case REG_ALM_T1_LOW:     return almT1Low ? 1 : 0;
    case REG_ALM_T1_HIGH:    return almT1High ? 1 : 0;
    case REG_ALM_T2_LOW:     return almT2Low ? 1 : 0;
    case REG_ALM_T2_HIGH:    return almT2High ? 1 : 0;
    case REG_ALM_T3_LOW:     return almT3Low ? 1 : 0;
    case REG_ALM_T3_HIGH:    return almT3High ? 1 : 0;
    case REG_ALM_T4_LOW:     return almT4Low ? 1 : 0;
    case REG_ALM_T4_HIGH:    return almT4High ? 1 : 0;

    case REG_ALM_PA_LOOP:    return almPaLoop ? 1 : 0;
    case REG_ALM_PB_LOOP:    return almPbLoop ? 1 : 0;

    case REG_PA_ALM_MIN:     return (uint16_t)paAlarmMinBarX10;
    case REG_PA_ALM_MAX:     return (uint16_t)paAlarmMaxBarX10;
    case REG_PA_ALM_DELAY_S: return paAlarmDelayS;

    case REG_PB_ALM_MIN:     return (uint16_t)pbAlarmMinBarX10;
    case REG_PB_ALM_MAX:     return (uint16_t)pbAlarmMaxBarX10;
    case REG_PB_ALM_DELAY_S: return pbAlarmDelayS;

    case REG_T1_MIN:         return (uint16_t)t1MinX10;
    case REG_T1_MAX:         return (uint16_t)t1MaxX10;
    case REG_T1_DELAY_S:     return t1AlarmDelayS;

    case REG_T2_MIN:         return (uint16_t)t2MinX10;
    case REG_T2_MAX:         return (uint16_t)t2MaxX10;
    case REG_T2_DELAY_S:     return t2AlarmDelayS;

    case REG_T3_MIN:         return (uint16_t)t3MinX10;
    case REG_T3_MAX:         return (uint16_t)t3MaxX10;
    case REG_T3_DELAY_S:     return t3AlarmDelayS;

    case REG_T4_MIN:         return (uint16_t)t4MinX10;
    case REG_T4_MAX:         return (uint16_t)t4MaxX10;
    case REG_T4_DELAY_S:     return t4AlarmDelayS;

    case REG_RUNSEC_LO:      return (uint16_t)(runSeconds & 0xFFFFu);
    case REG_RUNSEC_HI:      return (uint16_t)((runSeconds >> 16) & 0xFFFFu);
    case REG_RUNSEC_RESET:   return 0; // Solo escritura
    case REG_WDT_TIMEOUT_S:  return wdtTimeoutS;

    case REG_PID_OUT_MIN:    return pidOutMinX10;
    case REG_PID_OUT_MAX:    return pidOutMaxX10;
    case REG_PWM_FREQ:       return pwmFreqHz;
    case REG_PWM_RES:        return pwmResBits;
    case REG_PID_SAMPLE_MS:  return pidSampleMs;
    case REG_PID_MODE:       return pidMode;
    case REG_MANUAL_PWM_X10: return manualPwmX10;

    // ========== NUEVOS REGISTROS v59 ==========
    case REG_GAS_COOLER_STATE:     return gasCoolerActive ? 1 : 0;
    case REG_VEE_STATE:           return veeActive ? 1 : 0;
    case REG_GAS_COOLER_T_ENTRY_MAX: return (uint16_t)gasCooler_T_entry_max_X10;
    case REG_GAS_COOLER_T_ENTRY_MIN: return (uint16_t)gasCooler_T_entry_min_X10;
    case REG_GAS_COOLER_SC_DESIRED: return (uint16_t)gasCooler_SC_desired_X10;
    case REG_PA_SAT_TEMP:         return (uint16_t)(int16_t)(pa_sat_temp_C * 10.0f);
    case REG_SUBCOOLING_REAL:     return (uint16_t)(int16_t)(subcooling_real_C * 10.0f);

    default: return 0;
  }
}

static void applyTripDelayRefresh() {
  // no-op
}

bool writeHoldingRegister(uint16_t addr, uint16_t value, uint8_t &exCode) {
  exCode = 0x00;

  if (addr == REG_CMD_RUN) {
    if (value == 0) { cmdRun = false; return true; }
    if (value == 1) { cmdRun = true;  return true; }
    exCode = 0x03; return false;
  }

  if (addr == REG_ALM_BYPASS) {
    almBypass = (value != 0);
    prefs.putUChar("alm_byp", (uint8_t)(almBypass ? 1 : 0));
    return true;
  }

  if (addr == REG_ALM_MUTE_ALL) {
    almMuteAll = (value != 0);
    prefs.putUChar("alm_mute", (uint8_t)(almMuteAll ? 1 : 0));
    return true;
  }

  if (addr == REG_RUNSEC_RESET) {
    if (value == 1) {
      runSeconds = 0;
      prefs.putUInt("rsec", 0);
      return true;
    }
    exCode = 0x03; return false;
  }

  if (addr == REG_PA_SCALE_MIN) { pA_scaleMinBarX10 = (int16_t)value; prefs.putShort("pa_smin", (int16_t)value); return true; }
  if (addr == REG_PA_SCALE_MAX) { pA_scaleMaxBarX10 = (int16_t)value; prefs.putShort("pa_smax", (int16_t)value); return true; }
  if (addr == REG_PB_SCALE_MIN) { pB_scaleMinBarX10 = (int16_t)value; prefs.putShort("pb_smin", (int16_t)value); return true; }
  if (addr == REG_PB_SCALE_MAX) { pB_scaleMaxBarX10 = (int16_t)value; prefs.putShort("pb_smax", (int16_t)value); return true; }

  // Alarm thresholds/delays
  if (addr == REG_PA_ALM_MIN) { paAlarmMinBarX10 = (int16_t)value; prefs.putShort("pa_amin",(int16_t)value); return true; }
  if (addr == REG_PA_ALM_MAX) { paAlarmMaxBarX10 = (int16_t)value; prefs.putShort("pa_amax",(int16_t)value); return true; }
  if (addr == REG_PA_ALM_DELAY_S) { paAlarmDelayS = value; prefs.putUShort("pa_adel", value); applyTripDelayRefresh(); return true; }

  if (addr == REG_PB_ALM_MIN) { pbAlarmMinBarX10 = (int16_t)value; prefs.putShort("pb_amin",(int16_t)value); return true; }
  if (addr == REG_PB_ALM_MAX) { pbAlarmMaxBarX10 = (int16_t)value; prefs.putShort("pb_amax",(int16_t)value); return true; }
  if (addr == REG_PB_ALM_DELAY_S) { pbAlarmDelayS = value; prefs.putUShort("pb_adel", value); applyTripDelayRefresh(); return true; }

  if (addr == REG_T1_MIN) { t1MinX10 = (int16_t)value; prefs.putShort("t1min",(int16_t)value); return true; }
  if (addr == REG_T1_MAX) { t1MaxX10 = (int16_t)value; prefs.putShort("t1max",(int16_t)value); return true; }
  if (addr == REG_T1_DELAY_S) { t1AlarmDelayS = value; prefs.putUShort("t1del", value); applyTripDelayRefresh(); return true; }

  if (addr == REG_T2_MIN) { t2MinX10 = (int16_t)value; prefs.putShort("t2min",(int16_t)value); return true; }
  if (addr == REG_T2_MAX) { t2MaxX10 = (int16_t)value; prefs.putShort("t2max",(int16_t)value); return true; }
  if (addr == REG_T2_DELAY_S) { t2AlarmDelayS = value; prefs.putUShort("t2del", value); applyTripDelayRefresh(); return true; }

  if (addr == REG_T3_MIN) { t3MinX10 = (int16_t)value; prefs.putShort("t3min",(int16_t)value); return true; }
  if (addr == REG_T3_MAX) { t3MaxX10 = (int16_t)value; prefs.putShort("t3max",(int16_t)value); return true; }
  if (addr == REG_T3_DELAY_S) { t3AlarmDelayS = value; prefs.putUShort("t3del", value); applyTripDelayRefresh(); return true; }

  if (addr == REG_T4_MIN) { t4MinX10 = (int16_t)value; prefs.putShort("t4min",(int16_t)value); return true; }
  if (addr == REG_T4_MAX) { t4MaxX10 = (int16_t)value; prefs.putShort("t4max",(int16_t)value); return true; }
  if (addr == REG_T4_DELAY_S) { t4AlarmDelayS = value; prefs.putUShort("t4del", value); applyTripDelayRefresh(); return true; }

  // Start delay
  if (addr == REG_START_DELAY_S) { startDelayS = value; prefs.putUShort("sdel", value); return true; }

  // PID config
  if (addr == REG_PID_SETPOINT) { pidSetpointBarX10 = value; prefs.putUShort("sp", value); return true; }
  if (addr == REG_PID_KP) { pidKpX100 = value; prefs.putUShort("kp", value); return true; }
  if (addr == REG_PID_KI) { pidKiX1000 = value; prefs.putUShort("ki", value); return true; }
  if (addr == REG_PID_KD) { pidKdX100 = value; prefs.putUShort("kd", value); return true; }

  if (addr == REG_PID_OUT_MIN) { pidOutMinX10 = value; prefs.putUShort("omin", value); return true; }
  if (addr == REG_PID_OUT_MAX) { pidOutMaxX10 = value; prefs.putUShort("omax", value); return true; }
  if (addr == REG_PID_SAMPLE_MS) { pidSampleMs = value; prefs.putUShort("psmp", value); return true; }

  if (addr == REG_PID_MODE) { pidMode = value; prefs.putUShort("pidm", value); return true; }
  if (addr == REG_MANUAL_PWM_X10) { manualPwmX10 = value; prefs.putUShort("manp", value); return true; }

  // PWM config
  if (addr == REG_PWM_FREQ) {
    pwmFreqHz = value;
    prefs.putUShort("pwmf", value);
    pwmInit(pwmFreqHz, pwmResBits);
    return true;
  }
  if (addr == REG_PWM_RES) {
    pwmResBits = value;
    prefs.putUShort("pwmr", value);
    pwmInit(pwmFreqHz, pwmResBits);
    return true;
  }

  // WDT config
  if (addr == REG_WDT_TIMEOUT_S) {
    wdtTimeoutS = value;
    prefs.putUShort("wdts", value);
    wdtInitOrReconfig();
    return true;
  }

  // ========== NUEVOS REGISTROS v59 ==========
  if (addr == REG_GAS_COOLER_T_ENTRY_MAX) {
    gasCooler_T_entry_max_X10 = (int16_t)value;
    prefs.putShort("gc_tmax", (int16_t)value);
    return true;
  }
  if (addr == REG_GAS_COOLER_T_ENTRY_MIN) {
    gasCooler_T_entry_min_X10 = (int16_t)value;
    prefs.putShort("gc_tmin", (int16_t)value);
    return true;
  }
  if (addr == REG_GAS_COOLER_SC_DESIRED) {
    gasCooler_SC_desired_X10 = (int16_t)value;
    prefs.putShort("gc_sc", (int16_t)value);
    return true;
  }

  exCode = 0x02; // illegal address
  return false;
}

// Non-blocking Modbus reader
enum MbState { MB_IDLE, MB_HAVE_HEADER };
static MbState mbState = MB_IDLE;
static uint8_t mbHeader[7];
static uint8_t mbPdu[252];
static uint16_t mbNeedPdu = 0;
static uint16_t mbTransId = 0;
static uint8_t  mbUnitId = 0;
static uint32_t mbStartWait = 0;
static const uint32_t MB_FRAME_TIMEOUT_MS = 40;

void handleModbusTCP() {
  if (!modbusClient || !modbusClient.connected()) {
    WiFiClient newClient = modbusServer.available();
    if (newClient) {
      if (modbusClient) modbusClient.stop();
      modbusClient = newClient;
      mbState = MB_IDLE;
      logTS("Modbus client conectado");
    } else return;
  }
  if (!modbusClient.connected()) return;

  if (mbState == MB_HAVE_HEADER && (millis() - mbStartWait > MB_FRAME_TIMEOUT_MS)) {
    mbState = MB_IDLE;
    mbNeedPdu = 0;
  }

  if (mbState == MB_IDLE) {
    if (modbusClient.available() >= 7) {
      int r = modbusClient.read(mbHeader, 7);
      if (r != 7) { modbusClient.stop(); return; }

      mbTransId = ((uint16_t)mbHeader[0] << 8) | mbHeader[1];
      uint16_t protoId = ((uint16_t)mbHeader[2] << 8) | mbHeader[3];
      uint16_t len = ((uint16_t)mbHeader[4] << 8) | mbHeader[5];
      mbUnitId = mbHeader[6];

      if (protoId != 0 || len < 2 || len > 253) { modbusClient.stop(); return; }
      mbNeedPdu = len - 1;
      if (mbNeedPdu > sizeof(mbPdu)) { modbusClient.stop(); return; }
      mbState = MB_HAVE_HEADER;
      mbStartWait = millis();
    }
  }

  if (mbState == MB_HAVE_HEADER) {
    if (modbusClient.available() >= (int)mbNeedPdu) {
      int r = modbusClient.read(mbPdu, mbNeedPdu);
      if (r != (int)mbNeedPdu) { modbusClient.stop(); return; }
      processModbusPDU(modbusClient, mbTransId, mbUnitId, mbPdu, mbNeedPdu);
      mbState = MB_IDLE;
      mbNeedPdu = 0;
    }
  }

  if (modbusClient && !modbusClient.connected()) {
    modbusClient.stop();
    mbState = MB_IDLE;
    logTS("Modbus client desconectado");
  }
}

void processModbusPDU(WiFiClient &client, uint16_t transId, uint8_t unitId, const uint8_t* pdu, uint16_t pduLen) {
  if (pduLen < 1) return;
  uint8_t func = pdu[0];

  if (func == 0x03) {
    if (pduLen < 5) { sendModbusException(client, transId, unitId, func, 0x03); return; }
    uint16_t start = ((uint16_t)pdu[1] << 8) | pdu[2];
    uint16_t qty   = ((uint16_t)pdu[3] << 8) | pdu[4];

    if (qty < 1 || qty > 125) { sendModbusException(client, transId, unitId, func, 0x03); return; }
    if (start >= MODBUS_MAX_HREG || (start + qty) > MODBUS_MAX_HREG) {
      sendModbusException(client, transId, unitId, func, 0x02);
      return;
    }

    uint8_t resp[2 + 2*125];
    resp[0] = func;
    resp[1] = (uint8_t)(qty * 2);

    int idx = 2;
    for (uint16_t i=0; i<qty; i++) {
      uint16_t v = readHoldingRegister(start + i);
      resp[idx++] = highByte(v);
      resp[idx++] = lowByte(v);
    }

    uint16_t len = 1 + idx;
    writeMBAP(client, transId, len, unitId);
    client.write(resp, idx);
    return;
  }

  if (func == 0x06) {
    if (pduLen < 5) { sendModbusException(client, transId, unitId, func, 0x03); return; }
    uint16_t addr  = ((uint16_t)pdu[1] << 8) | pdu[2];
    uint16_t value = ((uint16_t)pdu[3] << 8) | pdu[4];

    if (addr >= MODBUS_MAX_HREG) { sendModbusException(client, transId, unitId, func, 0x02); return; }

    uint8_t ex = 0;
    bool ok = writeHoldingRegister(addr, value, ex);
    if (!ok) { sendModbusException(client, transId, unitId, func, ex); return; }

    uint16_t len = 1 + 5;
    writeMBAP(client, transId, len, unitId);
    client.write(pdu, 5);
    return;
  }

  sendModbusException(client, transId, unitId, func, 0x01);
}

// ===================== WEB =====================
String htmlMenu() {
  return "<nav>"
         "<a href='/'>Principal</a> | "
         "<a href='/wifi'>WiFi</a> | "
         "<a href='/config'>Config</a> | "
         "<a href='/alarms'>Alarmas</a> | "
         "<a href='/info'>Información</a>"
         "</nav><hr>";
}

String htmlHeader(const String& title) {
  String h;
  h.reserve(2600);
  h += "<!DOCTYPE html><html><head><meta charset='utf-8'>";
  h += "<meta name='viewport' content='width=device-width,initial-scale=1'>";
  h += "<title>" + title + "</title>";
  h += "<style>";
  h += "body{font-family:Arial,sans-serif;background:#fff;color:#111;margin:0;padding:0;}";
  h += ".wrap{max-width:760px;margin:0 auto;padding:18px 14px;}";
  h += "h1{font-size:1.4rem;margin:0 0 4px 0;}";
  h += ".sub{font-size:0.86rem;color:#555;margin-bottom:8px;}";
  h += "nav{margin:10px 0 16px 0;}";
  h += "nav a{margin-right:10px;text-decoration:none;color:#0b57d0;}";
  h += "nav a:hover{text-decoration:underline;}";
  h += ".sec{margin-top:14px;padding:10px;border:1px solid #ddd;border-radius:8px;}";
  h += "table{width:100%;border-collapse:collapse;margin-top:8px;}";
  h += "th,td{border:1px solid #ccc;padding:6px;font-size:0.92rem;text-align:left;}";
  h += "th{background:#f5f5f5;}";
  h += ".muted{color:#666;}";
  h += ".led{display:inline-block;width:14px;height:14px;border-radius:50%;border:1px solid #555;margin-right:6px;vertical-align:middle;}";
  h += ".led-red{background:#c00;}.led-green{background:#0a0;}.led-off{background:#9ca3af;}";
  h += "input,select,button{padding:6px;width:100%;box-sizing:border-box;}";
  h += "button{cursor:pointer;}";
  h += ".pill{display:inline-block;padding:2px 6px;border-radius:999px;font-size:0.82rem;border:1px solid #ddd;}";
  h += "</style></head><body><div class='wrap'>";
  h += "<h1>" + title + "</h1>";
  h += "<div class='sub'>BUILD: " + String(BUILD_STAMP) + " | TS: " + tsNow() + "</div>";
  h += htmlMenu();
  return h;
}

String htmlFooter() { return "</body></html>"; }

String ledSpan(const String& id, const String& colorClass) {
  return "<span id='" + id + "' class='led " + colorClass + "'></span>";
}

void handleRoot() {
  String s = htmlHeader("Principal - v59 GAS COOLER/VEE");

  s += "<div class='sec'><b>Red</b><br>";
  s += "AP SSID: <span id='ap_ssid' class='pill'></span> | AP IP: <span id='ap_ip' class='pill'></span><br>";
  s += "STA: <span id='sta_state' class='pill'></span> | IP: <span id='sta_ip' class='pill'></span>";
  s += "</div>";

  s += "<div class='sec'><b>Entradas digitales</b>";
  s += "<table><tr><th>Señal</th><th>Estado</th><th>Reg</th><th>R/W</th></tr>";
  s += "<tr><td>PIN16 Botón ON/OFF general</td><td>" + ledSpan("led16","led-off") + "<span id='v16'>-</span></td><td>0</td><td>R</td></tr>";
  s += "<tr><td>PIN17 Pulsador (físico)</td><td>" + ledSpan("led17","led-off") + "<span id='v17'>-</span></td><td>1</td><td>R/W</td></tr>";
  s += "<tr><td>Estado Marcha/Paro (real)</td><td>" + ledSpan("ledRun","led-off") + "<span id='vRun'>-</span></td><td>-</td><td>R</td></tr>";
  s += "<tr><td>PIN12 Alarma variador</td><td>" + ledSpan("led12","led-off") + "<span id='v12'>-</span></td><td>2</td><td>R</td></tr>";
  s += "<tr><td>PIN13 Emergencia</td><td>" + ledSpan("led13","led-off") + "<span id='v13'>-</span></td><td>3</td><td>R</td></tr>";
  s += "<tr><td>PIN14 Presostato Baja mecánico</td><td>" + ledSpan("led14","led-off") + "<span id='v14'>-</span></td><td>4</td><td>R</td></tr>";
  s += "<tr><td>PIN27 Presostato Alta mecánico</td><td>" + ledSpan("led27","led-off") + "<span id='v27'>-</span></td><td>5</td><td>R</td></tr>";
  s += "</table></div>";

  s += "<div class='sec'><b>Salidas digitales</b>";
  s += "<table><tr><th>Señal</th><th>Estado</th><th>Reg</th><th>R/W</th></tr>";
  s += "<tr><td>PIN23 RUN variador compresor</td><td>" + ledSpan("ledo23","led-off") + "<span id='vo23'>-</span></td><td>6</td><td>R</td></tr>";
  s += "<tr><td>PIN18 Alarma general</td><td>" + ledSpan("ledo18","led-off") + "<span id='vo18'>-</span></td><td>8</td><td>R</td></tr>";
  s += "<tr><td>PIN26 VEE (Válvula expansión)</td><td>" + ledSpan("ledo26","led-off") + "<span id='vo26'>-</span></td><td>82</td><td>R</td></tr>";
  s += "<tr><td>PIN22 GAS COOLER</td><td>" + ledSpan("ledo22","led-off") + "<span id='vo22'>-</span></td><td>81</td><td>R</td></tr>";
  s += "</table></div>";

  s += "<div class='sec'><b>Entradas analógicas</b>";
  s += "<table><tr><th>Sensor</th><th>Valor</th><th>Reg</th><th>Alarma</th></tr>";
  s += "<tr><td>PIN32 Temp aspiración</td><td><span id='t1'>-</span></td><td>7</td><td><span id='ta1'>-</span></td></tr>";
  s += "<tr><td>PIN33 Temp líquido (después interc.)</td><td><span id='t2'>-</span></td><td>9</td><td><span id='ta2'>-</span></td></tr>";
  s += "<tr><td>PIN39 Temp descarga</td><td><span id='t3'>-</span></td><td>10</td><td><span id='ta3'>-</span></td></tr>";
  s += "<tr><td>PIN36 Temp antes intercambiador</td><td><span id='t4'>-</span></td><td>21</td><td><span id='ta4'>-</span></td></tr>";
  s += "</table>";

  s += "<table style='margin-top:12px'><tr><th>Presión</th><th>mA</th><th>bar</th><th>Rango</th><th>Fault</th><th>Regs</th></tr>";
  s += "<tr><td>PIN34 Presión alta</td><td><span id='pa_ma'>-</span></td><td><span id='pa_bar'>-</span></td><td><span id='pa_rng'>-</span></td><td><span id='pa_fault'>-</span></td><td>11..15</td></tr>";
  s += "<tr><td>PIN35 Presión baja</td><td><span id='pb_ma'>-</span></td><td><span id='pb_bar'>-</span></td><td><span id='pb_rng'>-</span></td><td><span id='pb_fault'>-</span></td><td>16..20</td></tr>";
  s += "</table>";
  s += "</div>";

  s += "<div class='sec'><b>Control GAS COOLER</b>";
  s += "<table><tr><th>Parámetro</th><th>Valor</th><th>Reg</th><th>Umbrales</th></tr>";
  s += "<tr><td>T saturación R744</td><td><span id='pa_sat'>-</span></td><td>86</td><td>-</td></tr>";
  s += "<tr><td>Subenfriamiento real</td><td><span id='sc_real'>-</span></td><td>87</td><td>Deseado: <span id='sc_des'>-</span> (Reg 85)</td></tr>";
  s += "<tr><td>T entrada interc.</td><td><span id='t_entry'>-</span></td><td>21</td><td>Max: <span id='t_max'>-</span> (Reg 83) | Min: <span id='t_min'>-</span> (Reg 84)</td></tr>";
  s += "</table></div>";

  s += "<div class='sec'><b>PID</b> <span class='muted'>(aspiración = Presión B)</span>";
  s += "<table><tr><th>Modo</th><th>SP (bar)</th><th>Salida (%)</th><th>Duty</th></tr>";
  s += "<tr><td><span id='pid_mode'>-</span></td><td><span id='pid_sp'>-</span></td><td><span id='pid_out'>-</span></td><td><span id='pid_duty'>-</span></td></tr>";
  s += "</table></div>";

  s += "<script>";
  s += "function setText(id,txt){const e=document.getElementById(id);if(e)e.textContent=txt;}";
  s += "function setLed(id,on,color){const e=document.getElementById(id);if(!e)return; e.className='led '+(on?('led-'+color):'led-off');}";
  s += "function fmt(v,dec){if(v===null||v===undefined)return '-'; const n=Number(v); if(Number.isNaN(n))return '-'; return n.toFixed(dec);}";
  s += "async function postSet(reg,val){try{await fetch(\'/set\',{method:\'POST\',headers:{\'Content-Type\':\'application/x-www-form-urlencoded\'},body:(\'reg=\'+reg+\'&val=\'+val)});}catch(e){}}";
  s += "async function tick(){try{const r=await fetch('/api',{cache:'no-store'}); if(!r.ok) return; const j=await r.json();";
  s += "setText('ap_ssid', (j.ap&&j.ap.ssid)?j.ap.ssid:'-'); setText('ap_ip',(j.ap&&j.ap.ip)?j.ap.ip:'-');";
  s += "setText('sta_state',(j.sta&&j.sta.connected)?('Conectado'):'Desconectado'); setText('sta_ip',(j.sta&&j.sta.ip)?j.sta.ip:'-');";
  s += "const din=j.din||{}; const dout=j.dout||{}; const al=j.alarm||{};";
  s += "setLed('led16', !!din.pin16, 'green'); setText('v16', din.pin16?'ON':'OFF');";
  s += "setLed('led17', !!din.pin17, 'green'); setText('v17', din.pin17?'PULSO':'-');setLed('ledRun', !!(j.ctrl&&j.ctrl.run), 'green'); setText('vRun', (j.ctrl&&j.ctrl.run)?'MARCHA':'PARO');";
  s += "setLed('led12', true, (din.pin12?'red':'green')); setText('v12', din.pin12?'ALARM':'OK');";
  s += "setLed('led13', true, (din.pin13?'red':'green')); setText('v13', din.pin13?'ALARM':'OK');";
  s += "setLed('led14', true, (din.pin14?'red':'green')); setText('v14', din.pin14?'ALARM':'OK');";
  s += "setLed('led27', true, (din.pin27?'red':'green')); setText('v27', din.pin27?'ALARM':'OK');";
  s += "setLed('ledo23', !!dout.do23, 'green'); setText('vo23', dout.do23?'ON':'OFF');";
  s += "setLed('ledo18', !!dout.do18, 'red'); setText('vo18', dout.do18?'ON':'OFF');";
  s += "setLed('ledo26', !!dout.vee, 'green'); setText('vo26', dout.vee?'ON':'OFF');";
  s += "setLed('ledo22', !!dout.gasCooler, 'green'); setText('vo22', dout.gasCooler?'ON':'OFF');";
  s += "const t=j.ntc||{}; setText('t1', fmt(t.t1,1)+' °C'); setText('t2', fmt(t.t2,1)+' °C'); setText('t3', fmt(t.t3,1)+' °C'); setText('t4', fmt(t.t4,1)+' °C');";
  s += "function ta(low,high){return (low||high)?'ALARM':'OK';}";
  s += "setText('ta1', ta(al.t1Low,al.t1High)); setText('ta2', ta(al.t2Low,al.t2High)); setText('ta3', ta(al.t3Low,al.t3High)); setText('ta4', ta(al.t4Low,al.t4High));";
  s += "const pA=j.pA||{}; const pB=j.pB||{};";
  s += "setText('pa_ma', fmt(pA.mA,3)); setText('pa_bar', fmt(pA.bar,3)); setText('pa_rng', fmt(pA.min,1)+'..'+fmt(pA.max,1)); setText('pa_fault', pA.loopFault?'FAULT':'-');";
  s += "setText('pb_ma', fmt(pB.mA,3)); setText('pb_bar', fmt(pB.bar,3)); setText('pb_rng', fmt(pB.min,1)+'..'+fmt(pB.max,1)); setText('pb_fault', pB.loopFault?'FAULT':'-');";
  s += "const gas=j.gasCooler||{};";
  s += "setText('pa_sat', fmt(gas.satTemp,1)+' °C'); setText('sc_real', fmt(gas.subcoolingReal,1)+' K'); setText('sc_des', fmt(gas.subcoolingDesired,1)+' K');";
  s += "setText('t_entry', fmt(gas.tEntry,1)+' °C'); setText('t_max', fmt(gas.tMax,1)+' °C'); setText('t_min', fmt(gas.tMin,1)+' °C');";
  s += "const pid=j.pid||{}; setText('pid_mode', pid.mode||'-'); setText('pid_sp', fmt(pid.sp,2)); setText('pid_out', (pid.outX10!==undefined)?fmt(pid.outX10/10.0,1):'-'); setText('pid_duty', (pid.duty!==undefined)?String(pid.duty):'-');";
  s += "}catch(e){/*silencio*/}}";
  s += "tick(); setInterval(tick,1000);";
  s += "</script>";

  s += htmlFooter();
  server.send(200, "text/html", s);
}

void handleApi() {
  String json;
  json.reserve(2000);

  const bool staConn = WiFi.isConnected();
  const String staIp = staConn ? WiFi.localIP().toString() : String("");

  const bool din16 = (digitalRead(DI_MAIN_ON) == LOW);
  const bool din17 = (digitalRead(DI_RUN_TOG) == LOW);
  const bool din12 = (digitalRead(DI_VFD_ALM) == HIGH);
  const bool din13 = (digitalRead(DI_EMERG) == HIGH);
  const bool din14 = (digitalRead(DI_PS_LOW) == HIGH);
  const bool din27 = (digitalRead(DI_PS_HIGH) == HIGH);

  json += "{";

  json += "\"ap\":{\"ssid\":\"" + String(AP_SSID) + "\",\"ip\":\"" + WiFi.softAPIP().toString() + "\"},";
  json += "\"sta\":{\"connected\":" + String(staConn ? "true" : "false") + ",\"ip\":\"" + staIp + "\"},";

  json += "\"ctrl\":{";
  json += "\"mainOn\":" + String(mainOn ? "true" : "false") + ",";
  json += "\"cmdRun\":" + String(cmdRun ? "true" : "false") + ",";
  json += "\"run\":" + String(runActive ? "true" : "false") + ",";
  json += "\"startDelayS\":" + String(startDelayS) + ",";
  json += "\"delayActive\":" + String(startDelayActive ? "true" : "false");
  json += "},";

  json += "\"din\":{";
  json += "\"pin16\":" + String(din16 ? "true" : "false") + ",";
  json += "\"pin17\":" + String(din17 ? "true" : "false") + ",";
  json += "\"pin12\":" + String(din12 ? "true" : "false") + ",";
  json += "\"pin13\":" + String(din13 ? "true" : "false") + ",";
  json += "\"pin14\":" + String(din14 ? "true" : "false") + ",";
  json += "\"pin27\":" + String(din27 ? "true" : "false");
  json += "},";

  json += "\"dout\":{";
  json += "\"do23\":" + String(runActive ? "true" : "false") + ",";
  json += "\"do18\":" + String(alarmGeneral ? "true" : "false") + ",";
  json += "\"vee\":" + String(veeActive ? "true" : "false") + ",";
  json += "\"gasCooler\":" + String(gasCoolerActive ? "true" : "false");
  json += "},";

  json += "\"pA\":{";
  json += "\"mA\":" + String(pA_mA, 3) + ",";
  json += "\"bar\":" + String(pA_bar, 3) + ",";
  json += "\"min\":" + String(pA_scaleMinBarX10 / 10.0f, 1) + ",";
  json += "\"max\":" + String(pA_scaleMaxBarX10 / 10.0f, 1) + ",";
  json += "\"loopFault\":" + String(pA_loopFault ? "true" : "false");
  json += "},";

  json += "\"pB\":{";
  json += "\"mA\":" + String(pB_mA, 3) + ",";
  json += "\"bar\":" + String(pB_bar, 3) + ",";
  json += "\"min\":" + String(pB_scaleMinBarX10 / 10.0f, 1) + ",";
  json += "\"max\":" + String(pB_scaleMaxBarX10 / 10.0f, 1) + ",";
  json += "\"loopFault\":" + String(pB_loopFault ? "true" : "false");
  json += "},";

  json += "\"ntc\":{";
  json += "\"t1\":" + String(t1C, 1) + ",";
  json += "\"t2\":" + String(t2C, 1) + ",";
  json += "\"t3\":" + String(t3C, 1) + ",";
  json += "\"t4\":" + String(t4C, 1);
  json += "},";

  json += "\"gasCooler\":{";
  json += "\"satTemp\":" + String(pa_sat_temp_C, 1) + ",";
  json += "\"subcoolingReal\":" + String(subcooling_real_C, 1) + ",";
  json += "\"subcoolingDesired\":" + String((float)gasCooler_SC_desired_X10 / 10.0f, 1) + ",";
  json += "\"tEntry\":" + String(t4C_f, 1) + ",";
  json += "\"tMax\":" + String((float)gasCooler_T_entry_max_X10 / 10.0f, 1) + ",";
  json += "\"tMin\":" + String((float)gasCooler_T_entry_min_X10 / 10.0f, 1);
  json += "},";

  json += "\"pid\":{";
  json += "\"mode\":\"" + String((pidMode == 0) ? "MAN" : "AUTO") + "\",";
  json += "\"sp\":" + String(((float)pidSetpointBarX10) / 10.0f, 3) + ",";
  json += "\"outX10\":" + String(pidOutX10) + ",";
  json += "\"duty\":" + String(pwmDuty);
  json += "},";

  json += "\"alarm\":{";
  json += "\"general\":" + String(alarmGeneral ? "true" : "false") + ",";
  json += "\"first\":" + String(alarmCodeFirst) + ",";
  json += "\"bypass\":" + String(almBypass ? "true" : "false") + ",";
  json += "\"muteAll\":" + String(almMuteAll ? "true" : "false") + ",";

  json += "\"t1Low\":" + String(almT1Low ? "true" : "false") + ",";
  json += "\"t1High\":" + String(almT1High ? "true" : "false") + ",";
  json += "\"t2Low\":" + String(almT2Low ? "true" : "false") + ",";
  json += "\"t2High\":" + String(almT2High ? "true" : "false") + ",";
  json += "\"t3Low\":" + String(almT3Low ? "true" : "false") + ",";
  json += "\"t3High\":" + String(almT3High ? "true" : "false") + ",";
  json += "\"t4Low\":" + String(almT4Low ? "true" : "false") + ",";
  json += "\"t4High\":" + String(almT4High ? "true" : "false") + ",";

  json += "\"pALow\":" + String(almPaLow ? "true" : "false") + ",";
  json += "\"pAHigh\":" + String(almPaHigh ? "true" : "false") + ",";
  json += "\"pBLow\":" + String(almPbLow ? "true" : "false") + ",";
  json += "\"pBHigh\":" + String(almPbHigh ? "true" : "false") + ",";

  json += "\"loopFaultA\":" + String(pA_loopFault ? "true" : "false") + ",";
  json += "\"loopFaultB\":" + String(pB_loopFault ? "true" : "false") + ",";

  json += "\"vfd\":" + String(din12 ? "true" : "false") + ",";
  json += "\"emerg\":" + String(din13 ? "true" : "false") + ",";
  json += "\"psLow\":" + String(din14 ? "true" : "false") + ",";
  json += "\"psHigh\":" + String(din27 ? "true" : "false");

  json += "},";

  json += "\"runtime\":{\"ms\":" + String(millis()) + "}";
  json += "}";

  server.send(200, "application/json", json);
}

// [Las funciones restantes (handleApiRegs, handleWifi, handleWifiSave, handleConfig, handleSet, handleAlarms, handleInfo, handleNotFound) 
// se mantienen similares a la versión anterior, solo actualizando el número de registros y añadiendo los nuevos registros v59 donde sea necesario]

void handleApiRegs() {
  String json = "{";
  json += "\"u16\":[";
  for (uint16_t i=0;i<MODBUS_MAX_HREG;i++){
    json += String((uint16_t)readHoldingRegister(i));
    if(i<MODBUS_MAX_HREG-1) json += ",";
  }
  json += "],";

  json += "\"i16\":[";
  for (uint16_t i=0;i<MODBUS_MAX_HREG;i++){
    int16_t s = (int16_t)readHoldingRegister(i);
    json += String(s);
    if(i<MODBUS_MAX_HREG-1) json += ",";
  }
  json += "],";

  json += "\"ts\":\"" + tsNow() + "\"";
  json += "}";
  server.send(200, "application/json", json);
}

void handleWifi() {
  int n = WiFi.scanNetworks();

  String page = htmlHeader("Configuración WiFi");
  page += "<div class='sec'><b>Estado</b><br>";
  page += "AP: <b>" + String(AP_SSID) + "</b> IP: <b>" + WiFi.softAPIP().toString() + "</b><br>";
  page += "STA guardada: <b>" + (sta_ssid.length()? sta_ssid : String("-")) + "</b><br>";
  page += "</div>";

  page += "<div class='sec'><b>Guardar STA</b>";
  page += "<form method='POST' action='/wifi'>";
  page += "<label>SSID:</label><select name='ssid'>";
  if (n <= 0) page += "<option value=''>No se han encontrado redes</option>";
  else {
    for (int i=0; i<n; i++) {
      String ss = WiFi.SSID(i);
      page += "<option value='" + ss + "'";
      if (ss == sta_ssid) page += " selected";
      page += ">" + ss + " (" + String(WiFi.RSSI(i)) + " dBm)</option>";
    }
  }
  page += "</select>";
  page += "<label>Pass:</label><input type='password' name='pass' placeholder='Password'>";
  page += "<button type='submit'>Guardar y conectar</button>";
  page += "</form></div>";

  page += htmlFooter();
  server.send(200, "text/html", page);
  WiFi.scanDelete();
}

void handleWifiSave() {
  String ssid = server.hasArg("ssid") ? server.arg("ssid") : "";
  String pass = server.hasArg("pass") ? server.arg("pass") : "";
  ssid.trim(); pass.trim();

  String page = htmlHeader("WiFi - Resultado");

  if (ssid.length() == 0) {
    page += "<div class='sec'><span class='err'>SSID vacío</span></div>";
  } else {
    saveWifiConfig(ssid, pass);
    connectSTA(12000);
    syncTimeIfPossible();
    if (WiFi.status() == WL_CONNECTED) {
      page += "<div class='sec'><span class='ok'>Conectado</span><br>IP: <b>" + WiFi.localIP().toString() + "</b></div>";
    } else {
      page += "<div class='sec'><span class='err'>No conecta (timeout)</span></div>";
    }
  }

  page += "<a href='/wifi'>Volver</a>";
  page += htmlFooter();
  server.send(200, "text/html", page);
}

void handleConfig() {
  String page = htmlHeader("Config (Registros base 0) - v59");

  page += "<div class='sec'><b>IMPORTANTE</b><br>";
  page += "Modbus Poll en <b>Base 0</b>. Direcciones válidas: <b>0.." + String(MODBUS_MAX_HREG-1) + "</b>.<br>";
  page += "NUEVO v59: Control GAS COOLER (Reg 81-87)<br>";
  page += "<span class='muted'>ps = presostato (seguridad)</span></div>";

  auto rwOf = [&](int reg)->String{
    switch(reg){
      case REG_CMD_RUN:
      case REG_PA_SCALE_MIN: case REG_PA_SCALE_MAX:
      case REG_PB_SCALE_MIN: case REG_PB_SCALE_MAX:
      case REG_PID_SETPOINT: case REG_PID_KP: case REG_PID_KI: case REG_PID_KD:
      case REG_START_DELAY_S:
      case REG_PA_ALM_MIN: case REG_PA_ALM_MAX: case REG_PA_ALM_DELAY_S:
      case REG_PB_ALM_MIN: case REG_PB_ALM_MAX: case REG_PB_ALM_DELAY_S:
      case REG_T1_MIN: case REG_T1_MAX: case REG_T1_DELAY_S:
      case REG_T2_MIN: case REG_T2_MAX: case REG_T2_DELAY_S:
      case REG_T3_MIN: case REG_T3_MAX: case REG_T3_DELAY_S:
      case REG_T4_MIN: case REG_T4_MAX: case REG_T4_DELAY_S:
      case REG_RUNSEC_RESET:
      case REG_WDT_TIMEOUT_S:
      case REG_PID_OUT_MIN: case REG_PID_OUT_MAX:
      case REG_PWM_FREQ: case REG_PWM_RES:
      case REG_PID_SAMPLE_MS: case REG_PID_MODE:
      case REG_MANUAL_PWM_X10:
      case REG_GAS_COOLER_T_ENTRY_MAX: case REG_GAS_COOLER_T_ENTRY_MIN:
      case REG_GAS_COOLER_SC_DESIRED:
        return "R/W";
      default:
        return "R";
    }
  };

  auto row = [&](int reg, const String& name, const String& unit, const String& rw, int32_t val){
    String r="<tr><td>"+String(reg)+"</td><td>"+name+"</td><td>"+unit+"</td><td>"+rw+"</td>";
    r += "<td><span id='r" + String(reg) + "'>" + String(val) + "</span></td>";
    r += "<td>";
    if (rw == "R/W") {
      r += "<form method='POST' action='/set'>";
      r += "<input type='hidden' name='reg' value='"+String(reg)+"'>";
      r += "<input id='in" + String(reg) + "' name='val' type='number' value='"+String((int32_t)val)+"'>";
      r += "<button type='submit'>Escribir</button></form>";
    } else r += "-";
    r += "</td></tr>";
    return r;
  };

  auto isSigned = [&](int reg)->bool{
    return (reg==REG_T1||reg==REG_T2||reg==REG_T3||reg==REG_T4||reg==REG_PA_BAR||reg==REG_PB_BAR
            ||reg==REG_PA_ALM_MIN||reg==REG_PA_ALM_MAX||reg==REG_PB_ALM_MIN||reg==REG_PB_ALM_MAX
            ||reg==REG_T1_MIN||reg==REG_T1_MAX||reg==REG_T2_MIN||reg==REG_T2_MAX
            ||reg==REG_T3_MIN||reg==REG_T3_MAX||reg==REG_T4_MIN||reg==REG_T4_MAX
            ||reg==REG_PA_SCALE_MIN||reg==REG_PB_SCALE_MIN
            ||reg==REG_GAS_COOLER_T_ENTRY_MAX||reg==REG_GAS_COOLER_T_ENTRY_MIN||reg==REG_GAS_COOLER_SC_DESIRED
            ||reg==REG_PA_SAT_TEMP||reg==REG_SUBCOOLING_REAL);
  };

  page += "<div class='sec'><table>";
  page += "<tr><th>Reg</th><th>Nombre</th><th>Unidad</th><th>R/W</th><th>Valor</th><th style='width:120px'>Escritura</th></tr>";
  
  auto nameOf = [&](int reg)->String{
    switch(reg){
      case 0: return "DI_MAIN_ON";
      case 1: return "CMD_RUN";
      case 2: return "DI_VFD_ALM";
      case 3: return "DI_EMERG";
      case 4: return "DI ps baja (PIN14)";
      case 5: return "DI ps alta (PIN27)";
      case 6: return "DO_RUN";
      case 7: return "Temp aspiración (PIN32)";
      case 8: return "DO_ALM";
      case 9: return "Temp líquido (PIN33)";
      case 10: return "Temp descarga (PIN39)";
      case 11: return "P alta mA";
      case 12: return "P alta bar";
      case 13: return "P alta scale min";
      case 14: return "P alta scale max";
      case 15: return "P alta loop fault";
      case 16: return "P baja mA";
      case 17: return "P baja bar";
      case 18: return "P baja scale min";
      case 19: return "P baja scale max";
      case 20: return "P baja loop fault";
      case 21: return "Temp T4 (antes interc.)";
      case 22: return "PWM duty";
      case 23: return "PID out";
      case 24: return "PID setpoint";
      case 25: return "PID Kp";
      case 26: return "PID Ki";
      case 27: return "PID Kd";
      case 28: return "Start delay";
      case 29: return "ALM first code";
      case 30: return "ALM bypass";
      case 31: return "ALM emergency";
      case 32: return "ALM vfd";
      case 33: return "ALM ps high";
      case 34: return "ALM ps low";
      case 35: return "ALM PA low";
      case 36: return "ALM PA high";
      case 37: return "ALM PB low";
      case 38: return "ALM PB high";
      case 39: return "ALM T1 Aspiración baja";
      case 40: return "ALM T1 Aspiración alta";
      case 41: return "ALM T2 Líquido baja";
      case 42: return "ALM T2 Líquido alta";
      case 43: return "ALM T3 Descarga baja";
      case 44: return "ALM T3 Descarga alta";
      case 45: return "ALM T4 Antes interc. baja";
      case 46: return "ALM T4 Antes interc. alta";
      case 47: return "ALM P alta loop";
      case 48: return "ALM P baja loop";
      case 49: return "ALM mute all";
      case 50: return "P alta alarm min";
      case 51: return "P alta alarm max";
      case 52: return "P alta alarm delay";
      case 53: return "P baja alarm min";
      case 54: return "P baja alarm max";
      case 55: return "P baja alarm delay";
      case 56: return "Temp aspiración MIN";
      case 57: return "Temp aspiración MAX";
      case 58: return "Retardo alarma T aspiración";
      case 59: return "Temp líquido MIN";
      case 60: return "Temp líquido MAX";
      case 61: return "Retardo alarma T líquido";
      case 62: return "Temp descarga MIN";
      case 63: return "Temp descarga MAX";
      case 64: return "Retardo alarma T descarga";
      case 65: return "Temp antes interc. MIN";
      case 66: return "Temp antes interc. MAX";
      case 67: return "Retardo alarma T antes interc.";
      case 70: return "RUN seconds LO";
      case 71: return "RUN seconds HI";
      case 72: return "RUN reset";
      case 73: return "WDT timeout";
      case 74: return "PID out min";
      case 75: return "PID out max";
      case 76: return "PWM freq";
      case 77: return "PWM res";
      case 78: return "PID sample";
      case 79: return "PID mode";
      case 80: return "Manual PWM";
      case 81: return "GAS COOLER state";
      case 82: return "VEE state";
      case 83: return "GAS COOLER T entrada MAX";
      case 84: return "GAS COOLER T entrada MIN";
      case 85: return "GAS COOLER SC deseado";
      case 86: return "P alta sat temp";
      case 87: return "Subenfriamiento real";
      default: return "RESERVA";
    }
  };

  auto unitOf = [&](int reg)->String{
    switch(reg){
      case REG_PA_MA: case REG_PB_MA: return "mA";
      case REG_PA_BAR: case REG_PB_BAR:
      case REG_PA_SCALE_MIN: case REG_PA_SCALE_MAX:
      case REG_PB_SCALE_MIN: case REG_PB_SCALE_MAX:
      case REG_PA_ALM_MIN: case REG_PA_ALM_MAX:
      case REG_PB_ALM_MIN: case REG_PB_ALM_MAX:
        return "bar";
      case REG_T1: case REG_T2: case REG_T3: case REG_T4:
      case REG_T1_MIN: case REG_T1_MAX:
      case REG_T2_MIN: case REG_T2_MAX:
      case REG_T3_MIN: case REG_T3_MAX:
      case REG_T4_MIN: case REG_T4_MAX:
      case REG_GAS_COOLER_T_ENTRY_MAX: case REG_GAS_COOLER_T_ENTRY_MIN:
      case REG_PA_SAT_TEMP:
        return "°C";
      case REG_SUBCOOLING_REAL: case REG_GAS_COOLER_SC_DESIRED:
        return "K";
      case REG_START_DELAY_S:
      case REG_PA_ALM_DELAY_S: case REG_PB_ALM_DELAY_S:
      case REG_T1_DELAY_S: case REG_T2_DELAY_S: case REG_T3_DELAY_S: case REG_T4_DELAY_S:
      case REG_WDT_TIMEOUT_S:
        return "s";
      case REG_PWM_DUTY: case REG_MANUAL_PWM_X10:
      case REG_PID_OUT_X10:
        return "%";
      default: return "";
    }
  };

  for(int reg=0; reg<(int)MODBUS_MAX_HREG; reg++){
    String rw = rwOf(reg);
    int32_t v = isSigned(reg) ? (int16_t)readHoldingRegister(reg) : (uint16_t)readHoldingRegister(reg);
    page += row(reg, nameOf(reg), unitOf(reg), rw, v);
  }

  page += "</table>";
  page += "<div style='font-size:0.85rem;color:#555;margin-top:8px'>Tip: nombres reales y unidades en <a href='/info'>/info</a></div>";
  page += "</div>";

  page += R"JS(
<script>
const signedRegs = new Set([7,9,10,12,17,21,50,51,53,54,56,57,59,60,62,63,65,66,13,18,83,84,85,86,87]);

async function tickCfg(){
  try{
    const r = await fetch('/api_regs', {cache:'no-store'});
    const j = await r.json();
    for(let i=0;i<j.u16.length;i++){
      const el = document.getElementById('r'+i);
      if(!el) continue;
      const v = signedRegs.has(i) ? j.i16[i] : j.u16[i];
      el.textContent = v;

      const inp = document.getElementById('in'+i);
      if(inp && document.activeElement !== inp){
        inp.value = signedRegs.has(i) ? j.i16[i] : j.u16[i];
      }
    }
  }catch(e){}
}
tickCfg();
setInterval(tickCfg, 1000);
</script>
)JS";

  page += htmlFooter();
  server.send(200, "text/html", page);
}

void handleSet() {
  String page = htmlHeader("Escritura registro");
  if (!server.hasArg("reg") || !server.hasArg("val")) {
    page += "<div class='sec'><span class='err'>Faltan parámetros</span></div>";
  } else {
    uint16_t reg = (uint16_t)server.arg("reg").toInt();
    int32_t vIn = server.arg("val").toInt();
    uint16_t raw = (uint16_t)vIn;

    const bool signedReg =
      (reg==REG_T1||reg==REG_T2||reg==REG_T3||reg==REG_T4||reg==REG_PA_BAR||reg==REG_PB_BAR
       ||reg==REG_PA_SCALE_MIN||reg==REG_PB_SCALE_MIN
       ||reg==REG_PA_ALM_MIN||reg==REG_PA_ALM_MAX||reg==REG_PB_ALM_MIN||reg==REG_PB_ALM_MAX
       ||reg==REG_T1_MIN||reg==REG_T1_MAX||reg==REG_T2_MIN||reg==REG_T2_MAX
       ||reg==REG_T3_MIN||reg==REG_T3_MAX||reg==REG_T4_MIN||reg==REG_T4_MAX
       ||reg==REG_GAS_COOLER_T_ENTRY_MAX||reg==REG_GAS_COOLER_T_ENTRY_MIN||reg==REG_GAS_COOLER_SC_DESIRED);

    uint8_t ex=0;
    bool ok = writeHoldingRegister(reg, raw, ex);
    if (ok) page += "<div class='sec'><span class='ok'>OK</span> reg="+String(reg)+" val="+String(signedReg ? (int16_t)raw : (int32_t)raw)+"</div>";
    else page += "<div class='sec'><span class='err'>ERROR</span> exCode="+String(ex)+"</div>";
  }
  page += "<a href='/config'>Volver a Config</a>";
  page += htmlFooter();
  server.send(200, "text/html", page);
}

void handleAlarms() {
  String s = htmlHeader("Alarmas - v59");

  s += "<div class='sec'><b>Mandos</b><br>";
  s += "Puente alarmas (Reg " + String(REG_ALM_BYPASS) + "): <button id='btn_byp' type='button'>-</button> ";
  s += "&nbsp; Anular alarmas (Reg " + String(REG_ALM_MUTE_ALL) + "): <button id='btn_mute' type='button'>1</button>";
  s += "</div>";

  s += "<div class='sec'><b>Resumen</b><br>";
  s += "Alarma general: " + ledSpan("led_gen","led-off") + "<span id='gen_txt'>-</span><br>";
  s += "Código primera alarma: <b><span id='code1'>-</span></b> &nbsp; (Reg 29) <br>";
  s += "</div>";

  s += "<div class='sec'><b>Detalle</b>";
  s += "<table><tr><th>Alarma</th><th>Estado</th><th>Reg</th></tr>";

  auto row = [&](const String& name, const String& ledId, const String& txtId, int reg) {
    s += "<tr><td>" + name + "</td><td>" + ledSpan(ledId, "led-off") + "<span id='" + txtId + "'>-</span></td><td>" + String(reg) + "</td></tr>";
  };

  row("ALARMA BAJA Temp aspiración", "a_t1l", "a_t1l_t", REG_ALM_T1_LOW);
  row("ALARMA ALTA Temp aspiración", "a_t1h", "a_t1h_t", REG_ALM_T1_HIGH);
  row("ALARMA BAJA Temp líquido", "a_t2l", "a_t2l_t", REG_ALM_T2_LOW);
  row("ALARMA ALTA Temp líquido", "a_t2h", "a_t2h_t", REG_ALM_T2_HIGH);
  row("ALARMA BAJA Temp descarga", "a_t3l", "a_t3l_t", REG_ALM_T3_LOW);
  row("ALARMA ALTA Temp descarga", "a_t3h", "a_t3h_t", REG_ALM_T3_HIGH);
  row("ALARMA BAJA Temp antes intercambiador", "a_t4l", "a_t4l_t", REG_ALM_T4_LOW);
  row("ALARMA ALTA Temp antes intercambiador", "a_t4h", "a_t4h_t", REG_ALM_T4_HIGH);

  row("ALARMA BAJA Presión alta", "a_pal", "a_pal_t", REG_ALM_PA_LOW);
  row("ALARMA ALTA Presión alta", "a_pah", "a_pah_t", REG_ALM_PA_HIGH);
  row("ALARMA BAJA Presión baja", "a_pbl", "a_pbl_t", REG_ALM_PB_LOW);
  row("ALARMA ALTA Presión baja", "a_pbh", "a_pbh_t", REG_ALM_PB_HIGH);

  row("Loop fault Presión alta (mA)", "a_lfa", "a_lfa_t", 15);
  row("Loop fault Presión baja (mA)", "a_lfb", "a_lfb_t", 20);

  row("Alarma variador (PIN12)", "a_vfd", "a_vfd_t", 2);
  row("Emergencia (PIN13)", "a_emg", "a_emg_t", 3);
  row("Presostato Baja (PIN14)", "a_psl", "a_psl_t", 4);
  row("Presostato Alta (PIN27)", "a_psh", "a_psh_t", 5);

  s += "</table></div>";

  s += "<script>";
  s += "function setText(id,txt){const e=document.getElementById(id); if(e) e.textContent=txt;}";
  s += "function setLed(id,on,color){const e=document.getElementById(id); if(!e) return; e.className='led '+(on?('led-'+color):'led-off');}";
  s += "async function setReg(reg,val){await fetch('/set?reg='+reg+'&val='+val);}";
  s += "async function tick(){try{const r=await fetch('/api'); const j=await r.json();";
  s += "const a=j.alarm||{};";
  s += "setLed('led_gen', !!a.general, 'red'); setText('gen_txt', a.general?'FALLO':'OK');";
  s += "setText('code1', (a.first!==undefined)?String(a.first):'-');";
  s += "const byp=!!(a.bypass); const mute=!!(a.muteAll);";
  s += "const bb=document.getElementById('btn_byp'); if(bb){bb.textContent=byp?'ON':'OFF'; bb.onclick=()=>setReg(" + String(REG_ALM_BYPASS) + ", byp?0:1);}"; 
  s += "const bm=document.getElementById('btn_mute'); if(bm){bm.textContent=mute?'ON':'OFF'; bm.onclick=()=>setReg(" + String(REG_ALM_MUTE_ALL) + ", mute?0:1);}"; 
  s += "const map=[['a_t1l','a_t1l_t','t1Low'],['a_t1h','a_t1h_t','t1High'],['a_t2l','a_t2l_t','t2Low'],['a_t2h','a_t2h_t','t2High'],['a_t3l','a_t3l_t','t3Low'],['a_t3h','a_t3h_t','t3High'],['a_t4l','a_t4l_t','t4Low'],['a_t4h','a_t4h_t','t4High'],";
  s += "['a_pal','a_pal_t','pALow'],['a_pah','a_pah_t','pAHigh'],['a_pbl','a_pbl_t','pBLow'],['a_pbh','a_pbh_t','pBHigh'],['a_lfa','a_lfa_t','loopFaultA'],['a_lfb','a_lfb_t','loopFaultB'],['a_vfd','a_vfd_t','vfdAlm'],['a_emg','a_emg_t','emerg'],['a_psl','a_psl_t','psLow'],['a_psh','a_psh_t','psHigh']];";
  s += "for(const it of map){const led=it[0],txt=it[1],k=it[2]; const on=!!a[k]; setLed(led,on,'red'); setText(txt,on?'FALLO':'OK');}";
  s += "}catch(e){}} tick(); setInterval(tick,1000);";
  s += "</script>";

  s += htmlFooter();
  server.send(200, "text/html", s);
}

void handleInfo() {
  String p = htmlHeader("Información (pines + Modbus) - v59");

  p += "<div class='sec'><b>Pines usados</b><table>";
  p += "<tr><th>PIN</th><th>Función</th><th>Tipo</th></tr>";
  p += "<tr><td>23</td><td>RUN variador compresor</td><td>Salida (HIGH activo)</td></tr>";
  p += "<tr><td>18</td><td>Alarma general</td><td>Salida (HIGH activo)</td></tr>";
  p += "<tr><td>25</td><td>PWM a variador (0-10V externo)</td><td>Salida PWM</td></tr>";
  p += "<tr><td>26</td><td>VEE (Válvula expansión electrónica)</td><td>Salida (HIGH activo)</td></tr>";
  p += "<tr><td>22</td><td>GAS COOLER (control inteligente)</td><td>Salida (HIGH activo)</td></tr>";
  p += "<tr><td>34</td><td>Presión alta/descarga 4-20mA (PA)</td><td>Entrada analógica</td></tr>";
  p += "<tr><td>35</td><td>Presión baja/aspiración 4-20mA (PB)</td><td>Entrada analógica</td></tr>";
  p += "<tr><td>32</td><td>Temp aspiración (T1)</td><td>NTC (ADC1)</td></tr>";
  p += "<tr><td>33</td><td>Temp líquido (T2 - después interc.)</td><td>NTC (ADC1)</td></tr>";
  p += "<tr><td>39</td><td>Temp descarga (T3)</td><td>NTC (ADC1)</td></tr>";
  p += "<tr><td>36</td><td>Temp antes del intercambiador (T4 - entrada GAS COOLER)</td><td>NTC (ADC1)</td></tr>";
  p += "<tr><td>27</td><td>Presostato alta mecánico</td><td>Entrada digital (LOW activo)</td></tr>";
  p += "<tr><td>14</td><td>Presostato baja mecánico</td><td>Entrada digital (LOW activo)</td></tr>";
  p += "<tr><td>12</td><td>Alarma variador</td><td>Entrada digital (LOW activo)</td></tr>";
  p += "<tr><td>13</td><td>Emergencia</td><td>Entrada digital (LOW activo)</td></tr>";
  p += "<tr><td>16</td><td>Botón ON/OFF general</td><td>Entrada digital (LOW activo)</td></tr>";
  p += "<tr><td>17</td><td>Pulsador marcha/paro (toggle)</td><td>Entrada digital (LOW activo)</td></tr>";
  p += "</table></div>";

  p += "<div class='sec'><b>Registros Modbus (BASE 0) - v59</b>";
  p += "<table><tr><th>Reg</th><th>Nombre</th><th>Unidades / Escala</th><th>R/W</th></tr>";

  auto add = [&](int reg, const char* name, const char* unit, const char* rw){
    p += "<tr><td>"+String(reg)+"</td><td>"+String(name)+"</td><td>"+String(unit)+"</td><td>"+String(rw)+"</td></tr>";
  };

  // [Lista completa de registros similar a versiones anteriores, añadiendo los nuevos]
  add(81,  "GAS_COOLER_STATE", "1=ON", "R");
  add(82,  "VEE_STATE", "1=ON", "R");
  add(83,  "GAS_COOLER_T_ENTRY_MAX", "°C x0.1 (20.0°C default)", "R/W");
  add(84,  "GAS_COOLER_T_ENTRY_MIN", "°C x0.1 (15.0°C default)", "R/W");
  add(85,  "GAS_COOLER_SC_DESIRED", "K x0.1 (5.0K subenfriamiento default)", "R/W");
  add(86,  "PA_SAT_TEMP", "°C x0.1 (Tsat calculada R744)", "R");
  add(87,  "SUBCOOLING_REAL", "K x0.1 (subenfriamiento actual)", "R");

  p += "</table></div>";
  p += "<div class='sec'><b>Control GAS COOLER - Algoritmo</b><br>";
  p += "1. Si T_entrada > T_max (20°C) → GAS COOLER ON<br>";
  p += "2. Si T_entrada < T_min (15°C) → GAS COOLER OFF<br>";
  p += "3. Si Subenfriamiento_real < SC_deseado (5K) → GAS COOLER ON<br>";
  p += "4. Si no → GAS COOLER OFF<br>";
  p += "<span class='muted'>Subenfriamiento = Tsat(R744) - T_líquido(después interc.)</span></div>";
  
  p += htmlFooter();
  server.send(200, "text/html", p);
}

void handleNotFound() {
  server.send(404, "text/plain", "404");
}
