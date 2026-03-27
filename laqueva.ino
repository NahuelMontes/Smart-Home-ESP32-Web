/*
  Smart Home ESP32 — Firmware API compatible con tu web (v2 FIXES)
  Cambios solicitados:
   - Luces Noche (LDR): inversión de lógica (oscuro si % > umbral) y calibración por endpoint.
   - Cocina: /kitchen/test funcional, patrón más notorio y tono ~3.2 kHz (más fuerte) sin LEDC.
   - Sala: histeresis más corta para apagar antes (por defecto ON 25.0 / OFF 24.9) + ajustable en /api/th/temp.
   - Tender (SG92R): arranque seguro con attach→neutral→posición y detach para evitar giro al conectar.
   - Jardín: mapeo correcto para capacitivo (ADC bajo = mojado). Calibración wet/dry por endpoint.

  Endpoints (compatibles con tu HTML):
    /pir, /hall/status, /hall/led/on, /hall/led/off, /hall/auto/on, /hall/auto/off
    /living/status, /living/temp, /living/fan/on, /living/fan/off, /living/auto/on, /living/auto/off
    /kitchen/status, /kitchen/enable, /kitchen/disable, /kitchen/test, /kitchen/history
    /garden/status, /garden/pump, /garden/history, /garden/auto/on, /garden/auto/off
    /ambient/status, /ambient/leds/on, /ambient/leds/off, /ambient/auto/on, /ambient/auto/off

  Calibración rápida:
    /api/th/mq2?raw=NNN
    /api/th/temp?on=25&off=24.9
    /api/cal/soil?wet=1200&dry=2600
    /api/cal/ldr?dark=3000&bright=800&invert=1
    /api/th/ldr?pct=35
    /api/ldr/debounce?dark_ms=3000&light_ms=2000
    /api/th/pir?hold_ms=3000
*/

#include <WiFi.h>
#include <WebServer.h>
#include <ArduinoJson.h>
#include <DHT.h>
#include <ESP32Servo.h>

// ======== WiFi modo estación (cliente de LABO) ========
const char* WIFI_SSID = "LABO";   // nombre exacto de la red del cole
const char* WIFI_PASS = "";       // red abierta / sin contraseña

WebServer server(80);

// ---------------- Pines ----------------
#define PIN_PIR         27
#define PIN_FRONT_LED_A 16
#define PIN_FRONT_LED_B 17

#define PIN_DHT         26
#define DHTTYPE         DHT11
#define PIN_RELAY_FAN   19  // Activo HIGH

#define PIN_MQ2         34  // ADC
#define PIN_BUZZER      4   // Toggle micros()
#define PIN_RED_LED     5

#define PIN_SOIL        39  // ADC
#define PIN_PUMP        18

#define PIN_RAIN        25
#define PIN_SERVO       32

#define PIN_LDR         36  // ADC
#define PIN_NLED_1      23
#define PIN_NLED_2      13
#define PIN_NLED_3      12

// ---------------- Objetos ----------------
DHT dht(PIN_DHT, DHTTYPE);
Servo servoTender;

// --------- Helpers ---------
long clampLong(long v, long a, long b){ if(v<a) return a; if(v>b) return b; return v; }
float clampFloat(float v, float a, float b){ if(v<a) return a; if(v>b) return b; return v; }

// --------- Configurables ---------
// PIR (Frente)
bool  hallAuto = true;
bool  hallLed  = false;
bool  pirMotion = false;
unsigned long PIR_HOLD_MS = 3000;
unsigned long pirLastDetectMs = 0;

// Sala (DHT + Ventilador activo HIGH)


float TEMP_ON_C  = 25.0;   // histeresis ON
float TEMP_OFF_C = 24.5;   // histeresis OFF



const unsigned long DHT_PERIOD_MS = 1500;  // periodo DHT sala

// Cocina (MQ2 + Buzzer suave + LED rojo parpadeo)
bool  kitchenEnabled = true;
int   mq2Threshold   = 1800;     // Ajustable
bool  kitchenSmoke   = false;
bool  kitchenBuzzer  = false;
bool  kitchenLed     = false;
unsigned long mq2LastMs = 0;
const unsigned long MQ2_PERIOD_MS = 120; // lectura
const unsigned long MQ2_CLEAR_MS = 2500;
unsigned long mq2BelowStartMs = 0;

// /kitchen/test: fuerza 3 s de alarma independientemente del sensor
unsigned long kitchenTestUntilMs = 0;

// Buzzer por toggle (sin LEDC): ~3.2 kHz => half ~156 us
bool buzzerToneOn = false;
unsigned long buzzerLastUs = 0;
const unsigned long BUZZER_HALF_PERIOD_US = 156;
unsigned long buzzerPatternLastMs = 0;
bool buzzerBurstOn = false;
const unsigned long BUZZER_BURST_ON_MS  = 180;
const unsigned long BUZZER_BURST_OFF_MS = 150;

// Jardín (Soil + bomba con control por % seco)
// % seco: 0 = muy mojado, 100 = muy seco (según tu lectura en la web)
bool  gardenAuto = true;
float soilPct    = NAN;
unsigned long soilLastMs = 0;
const unsigned long SOIL_PERIOD_MS = 700;

bool  pumpOn           = false;
unsigned long pumpOnMs = 0;
unsigned long pumpDurationMs = 3000;              // duración actual de esta carrera
const unsigned long PUMP_MANUAL_DURATION_MS = 3000; // prueba desde la web (~3 s)
const unsigned long PUMP_AUTO_DURATION_MS   = 2000; // riego automático (~2 s)

float SOIL_ON_PCT  = 80.0;  // seco a partir de 80 % -> regar
float SOIL_OFF_PCT = 79.0;  // no se usa para disparo, pero lo dejamos como referencia

unsigned long pumpBlockUntilMs = 0;
const unsigned long PUMP_BLOCK_MS = 12000; // anti-rebote auto (~12 s)

bool soilWasDry = false; // para flanco: solo disparar al pasar de <80 a >=80

// Calibración Soil capacitivo (ADC bajo=mojado, alto=seco)
int soilADC_wet  = 1200;
int soilADC_dry  = 2600;

// Tender (lluvia + servo flanco, rearme 5 s)
bool rainState = false;
bool rainPrev  = false;
unsigned long rainDryStartMs = 0;
const unsigned long RAIN_REARM_MS = 5000;
int STOP_US  = 1500;          // detener (ajustar 1490–1510 si se mueve solo)
int RIGHT_US = 1700;          // abrir (alejado de 1500 = más rápido)
int LEFT_US  = 1300;          // cerrar
unsigned long RUN_MS = 300;   // tiempo de giro equivalente a ~90°
const bool RAIN_ACTIVE_LOW = true;         // D0=LOW con agua (HW-028 típico)
const unsigned long RAIN_DEBOUNCE_MS = 50; // anti-rebote lluvia
int servoAngle = 0;
bool tenderHoldAt90 = false;
bool servoAttached = false;

// Noche (LDR + LEDs, 3 s oscuridad para encender, 2 s luz para apagar)
bool INVERT_LDR = true; // ← invertido por tu hardware
bool ambientAuto = true;
bool ambientLeds = false;
bool ambientNight = false;
unsigned long ldrLastMs = 0;
const unsigned long LDR_PERIOD_MS = 120;
int ldrRaw = 0;                // 0..4095
int LDR_THRESHOLD_PCT = 35;    // umbral en %
unsigned long LDR_DARK_HOLD_MS = 3000;
unsigned long LDR_LIGHT_HOLD_MS = 2000;
// Calibración LDR simple a porcentaje
int ldrADC_dark   = 3000;  // mayor = más oscuro
int ldrADC_bright = 800;   // menor = más luz
unsigned long ldrDarkStartMs = 0;
unsigned long ldrLightStartMs = 0;

// Historias breves
struct HistEntry { unsigned long ts; int value; bool flag; unsigned long sec; };
const int MAX_HIST = 16;
HistEntry kitchenHist[MAX_HIST]; int kHistN=0;
HistEntry gardenHist[MAX_HIST];  int gHistN=0;
void pushKitchen(int value, bool smoke){
  kitchenHist[kHistN % MAX_HIST] = { millis(), value, smoke, 0 };
  kHistN++;
}
void pushGarden(unsigned long durMs){
  gardenHist[gHistN % MAX_HIST] = { millis(), 0, false, durMs/1000 };
  gHistN++;
}

// ---------------- Utilitarios ----------------
void cors(){
  server.sendHeader("Access-Control-Allow-Origin", "*");
  server.sendHeader("Access-Control-Allow-Methods", "GET,POST,OPTIONS");
  server.sendHeader("Access-Control-Allow-Headers", "Content-Type");
}
void sendJSON(const JsonDocument& doc){
  cors();
  String out; serializeJson(doc, out);
  server.send(200, "application/json", out);
}
void sendOK(){
  cors();
  server.send(200, "application/json", "{\"ok\":true}");
}
void sendNotFound(){
  cors();
  server.send(404, "application/json", "{\"ok\":false,\"err\":\"not_found\"}");
}

int mapToPct(int raw, int in_min, int in_max, bool invert){
  if (in_min == in_max) return 0;
  int lo = min(in_min, in_max);
  int hi = max(in_min, in_max);
  raw = (raw < lo) ? lo : (raw > hi ? hi : raw);
  float pct = (float)(raw - in_min) / (float)(in_max - in_min) * 100.0f;
  if (invert) pct = 100.0f - pct;
  int p = (int)(pct + 0.5f);
  if (p<0) p=0; if (p>100) p=100;
  return p;
}

// ------------ PINS & SERVO -------------
void setupPins(){
  pinMode(PIN_PIR, INPUT_PULLUP);
  pinMode(PIN_FRONT_LED_A, OUTPUT);
  pinMode(PIN_FRONT_LED_B, OUTPUT);
  digitalWrite(PIN_FRONT_LED_A, LOW);
  digitalWrite(PIN_FRONT_LED_B, LOW);

  pinMode(PIN_RELAY_FAN, OUTPUT);
  digitalWrite(PIN_RELAY_FAN, LOW); // activo HIGH -> OFF

  pinMode(PIN_BUZZER, OUTPUT);
  digitalWrite(PIN_BUZZER, LOW);
  pinMode(PIN_RED_LED, OUTPUT);
  digitalWrite(PIN_RED_LED, LOW);

  pinMode(PIN_PUMP, OUTPUT);
  digitalWrite(PIN_PUMP, LOW);

  pinMode(PIN_RAIN, INPUT_PULLUP);

  pinMode(PIN_NLED_1, OUTPUT);
  pinMode(PIN_NLED_2, OUTPUT);
  pinMode(PIN_NLED_3, OUTPUT);
  digitalWrite(PIN_NLED_1, LOW);
  digitalWrite(PIN_NLED_2, LOW);
  digitalWrite(PIN_NLED_3, LOW);
}

void servoAttachIfNeeded(){
  if (!servoAttached){
    servoTender.attach(PIN_SERVO, 1000, 2000);
    servoTender.writeMicroseconds(STOP_US);
 // SG92R
    servoAttached = true;
    delay(50);
  }
}
void servoDetachIfNeeded(){
  if (servoAttached){
    servoTender.detach();
    servoAttached = false;
  }
}
void servoSafeStart(){
  // Sólo asegurar que el servo arranca "parado", sin forzar un ángulo
  servoAttachIfNeeded();
  servoTender.writeMicroseconds(STOP_US);  // normalmente 1500us = stop
  delay(300);                              // un tiempito para estabilizar
  servoDetachIfNeeded();
}


// ---------------- Lógica zonas (no bloqueante) ----------------
void loopHall(){
  bool detected = (digitalRead(PIN_PIR) == HIGH); // ajustá si tu PIR es activo LOW
  if (detected){
    pirMotion = true;
    pirLastDetectMs = millis();
  } else {
    if (pirMotion && (millis() - pirLastDetectMs >= PIR_HOLD_MS)) pirMotion = false;
  }
  bool shouldLed = hallLed;
  if (hallAuto) shouldLed = pirMotion;
  digitalWrite(PIN_FRONT_LED_A, shouldLed ? HIGH : LOW);
  digitalWrite(PIN_FRONT_LED_B, shouldLed ? HIGH : LOW);
}



void updateBuzzerPattern(){
  bool needBuzzer = kitchenBuzzer || (millis() < kitchenTestUntilMs);
  if (needBuzzer){
    if (!buzzerBurstOn){
      if (millis() - buzzerPatternLastMs >= BUZZER_BURST_OFF_MS){
        buzzerBurstOn = true;
        buzzerPatternLastMs = millis();
        buzzerToneOn = true;
      }
    } else {
      if (millis() - buzzerPatternLastMs >= BUZZER_BURST_ON_MS){
        buzzerBurstOn = false;
        buzzerPatternLastMs = millis();
        buzzerToneOn = false;
        digitalWrite(PIN_BUZZER, LOW);
      }
    }
  } else {
    buzzerBurstOn = false;
    buzzerToneOn  = false;
    digitalWrite(PIN_BUZZER, LOW);
  }
}

void loopBuzzerTone(){
  if (buzzerToneOn){
    unsigned long nowUs = micros();
    if (nowUs - buzzerLastUs >= BUZZER_HALF_PERIOD_US){
      buzzerLastUs = nowUs;
      int v = digitalRead(PIN_BUZZER);
      digitalWrite(PIN_BUZZER, v ? LOW : HIGH);
    }
  }
}

void loopKitchen(){
  bool inTest = (millis() < kitchenTestUntilMs);
  if (inTest){
    kitchenLed    = true;
    kitchenBuzzer = true;
    kitchenSmoke  = true;
  }

  if (millis() - mq2LastMs >= MQ2_PERIOD_MS){
    mq2LastMs = millis();
    int raw = analogRead(PIN_MQ2); // 0..4095
    bool smoke = (raw > mq2Threshold);

    if (!inTest){
      if (!smoke){
        if (mq2BelowStartMs == 0) mq2BelowStartMs = millis();
        if (millis() - mq2BelowStartMs >= MQ2_CLEAR_MS){
          kitchenSmoke  = false;
          kitchenBuzzer = false;
          kitchenLed    = false;
        }
      } else {
        mq2BelowStartMs = 0;
        if (kitchenEnabled){
          kitchenSmoke  = true;
          kitchenBuzzer = true;
          kitchenLed    = true;
        }
      }
    }

    static bool ledPhase = false;
    static unsigned long lastBlink = 0;
    const unsigned long BLINK_MS = 200;
    if (kitchenLed || inTest){
      if (millis() - lastBlink >= BLINK_MS){
        lastBlink = millis();
        ledPhase = !ledPhase;
        digitalWrite(PIN_RED_LED, ledPhase ? HIGH : LOW);
      }
    } else {
      digitalWrite(PIN_RED_LED, LOW);
    }
    pushKitchen(raw, smoke || inTest);
  }

  updateBuzzerPattern();
  loopBuzzerTone();

  if (!inTest && !kitchenSmoke){
    kitchenLed = false;
  }
}

void loopGarden(){
  unsigned long now = millis();

  // 1) Gestionar duración de la bomba (auto + manual)
  if (pumpOn && (now - pumpOnMs >= pumpDurationMs)){
    pumpOn = false;
    digitalWrite(PIN_PUMP, LOW);
    // Log de riego (segundos)
    pushGarden(pumpDurationMs);
    // Bloqueo de auto-riego por un tiempo para evitar ciclos seguidos
    pumpBlockUntilMs = now + PUMP_BLOCK_MS;
  }

  // 2) Lectura periódica del sensor de suelo
  if (now - soilLastMs >= SOIL_PERIOD_MS){
    soilLastMs = now;
    int raw = analogRead(PIN_SOIL);
    // Capacitivo: raw bajo = mojado, alto = seco → mapeamos a % seco
    int pctDry = mapToPct(raw, soilADC_wet, soilADC_dry, false); // 0..100 (0=mojado,100=seco)
    soilPct = pctDry;

    // Lógica automática:
    // - solo si gardenAuto == true
    // - solo si la bomba está apagada
    // - solo si recién pasamos a "seco" (flanco: antes NO seco, ahora seco)
    // - solo si respetamos el bloqueo (cooldown)
    bool isDryNow = (soilPct >= SOIL_ON_PCT);
    if (gardenAuto &&
        !pumpOn &&
        isDryNow &&
        !soilWasDry &&
        now >= pumpBlockUntilMs){
      // Activar bomba ~2 s automáticamente
      pumpOn         = true;
      pumpOnMs       = now;
      pumpDurationMs = PUMP_AUTO_DURATION_MS;
      digitalWrite(PIN_PUMP, HIGH);
    }

    // Actualizar flanco
    soilWasDry = isDryNow;
  }
}

void loopTender(){
  unsigned long now = millis();
  // Lectura lluvia con debounce y polaridad
  static bool lastRaw = false;
  static unsigned long edgeMs = 0;
  bool level = digitalRead(PIN_RAIN);
  bool wetRaw = RAIN_ACTIVE_LOW ? (level == LOW) : (level == HIGH);
  if (wetRaw != lastRaw) { lastRaw = wetRaw; edgeMs = millis(); }
  if (millis() - edgeMs >= RAIN_DEBOUNCE_MS) {
    rainState = wetRaw;
  }
  bool wet = rainState;

  // Gestionar fin de giro cronometrado
  static bool tenderSpinning = false;
  static unsigned long tenderSpinStart = 0;
  static int tenderSpinCmd = STOP_US;
  if (tenderSpinning && (now - tenderSpinStart >= RUN_MS)) {
    servoTender.writeMicroseconds(STOP_US);
    delay(30);
    tenderSpinning = false;
    tenderSpinCmd = STOP_US;
  }

  // Estados abrir/cerrar
  static bool tenderOpened = false;
  static unsigned long rainDrySince = 0;
  static bool wasWet = false;

  // Flanco de mojado -> abrir (giro horario por RUN_MS y parar)
  if (!wasWet && wet) {
    servoAttachIfNeeded();
    tenderSpinCmd = RIGHT_US;
    servoTender.writeMicroseconds(tenderSpinCmd);
    tenderSpinning = true;
    tenderSpinStart = millis();
    tenderOpened = true;
    rainDrySince = 0;
  }
  wasWet = wet;

  if (!wet) {
    if (rainDrySince == 0) rainDrySince = now;
    if (tenderOpened && !tenderSpinning && (now - rainDrySince >= RAIN_REARM_MS)) {
      // Seco sostenido -> cerrar (giro antihorario por RUN_MS y parar)
      servoAttachIfNeeded();
      tenderSpinCmd = LEFT_US;
      servoTender.writeMicroseconds(tenderSpinCmd);
      tenderSpinning = true;
      tenderSpinStart = millis();
      tenderOpened = false;
      rainDrySince = 0;
    }
  } else {
    rainDrySince = 0;
  }

}

void loopAmbient(){
  if (millis() - ldrLastMs >= LDR_PERIOD_MS){
    ldrLastMs = millis();
    ldrRaw = analogRead(PIN_LDR);
    int pctDark = mapToPct(ldrRaw, ldrADC_bright, ldrADC_dark, false); // 0..100 (0=brillo,100=oscuro)
    bool isDark = INVERT_LDR ? (pctDark >= LDR_THRESHOLD_PCT)
                             : (pctDark <= LDR_THRESHOLD_PCT); // inversión según hardware

    if (ambientAuto){
      if (isDark){
        if (ldrDarkStartMs == 0) ldrDarkStartMs = millis();
        ldrLightStartMs = 0;
        if (!ambientNight && (millis() - ldrDarkStartMs >= LDR_DARK_HOLD_MS)){
          ambientNight = true;
          ambientLeds  = true;
        }
      } else {
        if (ldrLightStartMs == 0) ldrLightStartMs = millis();
        ldrDarkStartMs = 0;
        if (ambientNight && (millis() - ldrLightStartMs >= LDR_LIGHT_HOLD_MS)){
          ambientNight = false;
          ambientLeds  = false;
        }
      }
    }
    digitalWrite(PIN_NLED_1, ambientLeds ? HIGH : LOW);
    digitalWrite(PIN_NLED_2, ambientLeds ? HIGH : LOW);
    digitalWrite(PIN_NLED_3, ambientLeds ? HIGH : LOW);
  }
}

// ---------------- HTTP API ----------------
void sendStatusHall(){
  StaticJsonDocument<128> doc;
  doc["motion"] = pirMotion;
  doc["led"]    = hallLed;
  doc["auto"]   = hallAuto;
  sendJSON(doc);
}


void sendStatusKitchen(){
  StaticJsonDocument<160> doc;
  doc["smoke"]  = kitchenSmoke || (millis() < kitchenTestUntilMs);
  doc["buzzer"] = kitchenBuzzer || (millis() < kitchenTestUntilMs);
  doc["led"]    = kitchenLed    || (millis() < kitchenTestUntilMs);
  doc["enabled"]= kitchenEnabled;
  sendJSON(doc);
}
void sendStatusGarden(){
  StaticJsonDocument<160> doc;
  if (!isnan(soilPct)) doc["soil"] = soilPct;
  doc["pump"] = pumpOn;
  doc["auto"] = gardenAuto;
  sendJSON(doc);
}
void sendStatusAmbient(){
  StaticJsonDocument<192> doc;
  doc["ldr_raw"] = ldrRaw;
  doc["night"]   = ambientNight;
  doc["leds"]    = ambientLeds;
  doc["auto"]    = ambientAuto;
  sendJSON(doc);
}

void setupRoutes(){
  setupRoutesLiving();
  // CORS / 404
  server.onNotFound([](){
    if (server.method() == HTTP_OPTIONS){
      cors(); server.send(204);
    } else {
      sendNotFound();
    }
  });

  // -------- HALL / FRENTE --------
  server.on("/pir", HTTP_GET, [](){
    StaticJsonDocument<64> doc; doc["motion"]=pirMotion; sendJSON(doc);
  });
  server.on("/hall/status", HTTP_GET, sendStatusHall);
  server.on("/hall/led/on",  HTTP_GET, [](){ hallLed=true;  sendStatusHall(); });
  server.on("/hall/led/off", HTTP_GET, [](){ hallLed=false; sendStatusHall(); });
  server.on("/hall/auto/on",  HTTP_GET, [](){ hallAuto=true;  sendStatusHall(); });
  server.on("/hall/auto/off", HTTP_GET, [](){ hallAuto=false; sendStatusHall(); });

  // -------- LIVING / SALA --------

  // -------- KITCHEN / COCINA --------
  server.on("/kitchen/status",  HTTP_GET, sendStatusKitchen);
  server.on("/kitchen/enable",  HTTP_GET, [](){ kitchenEnabled=true;  sendStatusKitchen(); });
  server.on("/kitchen/disable", HTTP_GET, [](){ kitchenEnabled=false; kitchenBuzzer=false; kitchenLed=false; updateBuzzerPattern(); sendStatusKitchen(); });
  server.on("/kitchen/test",    HTTP_GET, [](){
    kitchenEnabled = true;
    kitchenTestUntilMs = millis() + 3000;
    buzzerPatternLastMs = millis(); buzzerBurstOn = false; buzzerToneOn=false;
    sendStatusKitchen();
  });
  server.on("/kitchen/history", HTTP_GET, [](){
    StaticJsonDocument<512> doc;
    JsonArray arr = doc.to<JsonArray>();
    int n = min(kHistN, MAX_HIST);
    for (int i=0;i<n;i++){
      int idx = (kHistN - n + i) % MAX_HIST;
      JsonObject o = arr.createNestedObject();
      o["ts"]    = kitchenHist[idx].ts;
      o["value"] = kitchenHist[idx].value;
      o["smoke"] = kitchenHist[idx].flag;
    }
    sendJSON(doc);
  });

  // -------- GARDEN / JARDÍN --------
  server.on("/garden/status", HTTP_GET, sendStatusGarden);
  server.on("/garden/pump",   HTTP_GET, [](){
    if (!pumpOn){
      pumpOn         = true;
      pumpOnMs       = millis();
      pumpDurationMs = PUMP_MANUAL_DURATION_MS; // prueba manual ~3 s
      digitalWrite(PIN_PUMP, HIGH);
    }
    sendStatusGarden();
  });
  server.on("/garden/history", HTTP_GET, [](){
    StaticJsonDocument<512> doc;
    JsonArray arr = doc.to<JsonArray>();
    int n = min(gHistN, MAX_HIST);
    for (int i=0;i<n;i++){
      int idx = (gHistN - n + i) % MAX_HIST;
      JsonObject o = arr.createNestedObject();
      o["ts"]  = gardenHist[idx].ts;
      o["sec"] = gardenHist[idx].sec;
    }
    sendJSON(doc);
  });
  server.on("/garden/auto/on",  HTTP_GET, [](){ gardenAuto=true;  sendStatusGarden(); });
  server.on("/garden/auto/off", HTTP_GET, [](){ gardenAuto=false; sendStatusGarden(); });

  // -------- AMBIENT / NOCHE --------
  server.on("/ambient/status", HTTP_GET, sendStatusAmbient);
  server.on("/ambient/leds/on",  HTTP_GET, [](){ ambientLeds=true;  digitalWrite(PIN_NLED_1,HIGH);digitalWrite(PIN_NLED_2,HIGH);digitalWrite(PIN_NLED_3,HIGH); sendStatusAmbient(); });
  server.on("/ambient/leds/off", HTTP_GET, [](){ ambientLeds=false; digitalWrite(PIN_NLED_1,LOW); digitalWrite(PIN_NLED_2,LOW); digitalWrite(PIN_NLED_3,LOW);  sendStatusAmbient(); });
  server.on("/ambient/auto/on",  HTTP_GET, [](){ ambientAuto=true;  sendStatusAmbient(); });
  server.on("/ambient/auto/off", HTTP_GET, [](){ ambientAuto=false; sendStatusAmbient(); });

  // -------- Calibración / thresholds --------
  server.on("/api/th/mq2", HTTP_GET, [](){
    if (server.hasArg("raw")) mq2Threshold = clampLong(server.arg("raw").toInt(), 0, 4095);
    StaticJsonDocument<96> doc; doc["mq2_raw_th"] = mq2Threshold; sendJSON(doc);
  });
  server.on("/api/th/temp", HTTP_GET, [](){
    if (server.hasArg("on"))  TEMP_ON_C  = server.arg("on").toFloat();
    if (server.hasArg("off")) TEMP_OFF_C = server.arg("off").toFloat();
    if (TEMP_OFF_C > TEMP_ON_C) TEMP_OFF_C = TEMP_ON_C;
    StaticJsonDocument<128> doc; doc["on"]=TEMP_ON_C; doc["off"]=TEMP_OFF_C; sendJSON(doc);
  });
  server.on("/api/cal/soil", HTTP_GET, [](){
    if (server.hasArg("wet")) soilADC_wet = clampLong(server.arg("wet").toInt(), 0, 4095);
    if (server.hasArg("dry")) soilADC_dry = clampLong(server.arg("dry").toInt(), 0, 4095);
    StaticJsonDocument<160> doc; doc["wet"]=soilADC_wet; doc["dry"]=soilADC_dry; sendJSON(doc);
  });
  server.on("/api/cal/ldr", HTTP_GET, [](){
    if (server.hasArg("dark"))   ldrADC_dark   = clampLong(server.arg("dark").toInt(), 0, 4095);
    if (server.hasArg("bright")) ldrADC_bright = clampLong(server.arg("bright").toInt(), 0, 4095);
    if (server.hasArg("invert")) INVERT_LDR = server.arg("invert").toInt()!=0;
    StaticJsonDocument<160> doc; doc["dark"]=ldrADC_dark; doc["bright"]=ldrADC_bright; doc["invert"]=INVERT_LDR; sendJSON(doc);
  });
  server.on("/api/th/ldr", HTTP_GET, [](){
    if (server.hasArg("pct")) LDR_THRESHOLD_PCT = clampLong(server.arg("pct").toInt(), 0, 100);
    StaticJsonDocument<96> doc; doc["ldr_pct"] = LDR_THRESHOLD_PCT; doc["invert"]=INVERT_LDR; sendJSON(doc);
  });
  server.on("/api/ldr/debounce", HTTP_GET, [](){
    if (server.hasArg("dark_ms"))  LDR_DARK_HOLD_MS  = clampLong(server.arg("dark_ms").toInt(), 0, 600000);
    if (server.hasArg("light_ms")) LDR_LIGHT_HOLD_MS = clampLong(server.arg("light_ms").toInt(), 0, 600000);
    StaticJsonDocument<128> doc; doc["ldr_dark_ms"]=LDR_DARK_HOLD_MS; doc["ldr_light_ms"]=LDR_LIGHT_HOLD_MS; sendJSON(doc);
  });
  server.on("/api/th/pir", HTTP_GET, [](){
    if (server.hasArg("hold_ms")) PIR_HOLD_MS = clampLong(server.arg("hold_ms").toInt(), 0, 600000);
    StaticJsonDocument<96> doc; doc["pir_hold_ms"]=PIR_HOLD_MS; sendJSON(doc);
  });
}

// ---------------- Setup/Loop ----------------
void setup() {
  setupLiving();
  Serial.begin(115200);
  setupPins();
  dht.begin();
  servoSafeStart();

  // ---- WiFi en modo estación (cliente de LABO) ----
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID);    // red abierta, sin contraseña

  Serial.print("Conectando a ");
  Serial.println(WIFI_SSID);

  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }

  Serial.println();
  Serial.println("WiFi conectado!");
  Serial.print("IP asignada: ");
  Serial.println(WiFi.localIP());

  setupRoutes();
  server.begin();
}

void loop() {
  server.handleClient();

  loopHall();
  loopLiving();
  loopKitchen();
  loopGarden();
  loopTender();
  loopAmbient();
}


// ========================= SALA (LIVING) — MÓDULO V3 =========================
// Pines (mantener igual que tu proyecto)
#ifndef PIN_DHT_SALA
#define PIN_DHT_SALA     26      // DHT11 (1-wire)
#endif
#ifndef PIN_RELAY_FAN
#define PIN_RELAY_FAN    19      // Relé ventilador (ACTIVO HIGH)
#endif


// --- Tiempos y anti-rebote ---
static const unsigned long FAN_MIN_ON_MS       = 2000;  // mínimo 2 s encendido
static const unsigned long FAN_MIN_TOGGLE_MS   = 800;   // 0.8 s entre conmutaciones
static const unsigned long MANUAL_LOCK_MS      = 6000;  // prioridad manual 6 s
static const unsigned long FAN_DEFER_MS        = 400;   // diferir 400 ms la conmutación desde la web

// --- Estado Sala ---
static bool  livingAuto   = true;    // auto al iniciar si querés
static bool  livingFan    = false;   // estado del relé (lógico)
static float lastTempC    = NAN;
static float lastHum      = NAN;

static unsigned long dhtLastMs             = 0;
static unsigned long fanLastToggleMs       = 0;
static unsigned long fanTurnOnMs           = 0;
static unsigned long livingManualLockUntil = 0;

// Acciones diferidas para no conmutar durante la respuesta HTTP
// -1 = sin pedido; 0 = OFF; 1 = ON
static int            pendingFanState = -1;
static unsigned long  pendingFanAtMs  = 0;

// --- Helper CORS JSON (usa el server global de tu sketch) ---
static inline void sendJSON_CORS(const String& js, int code = 200) {
  server.sendHeader("Access-Control-Allow-Origin", "*");
  server.sendHeader("Cache-Control", "no-store");
  server.send(code, "application/json", js);
}

// --- Inicialización de pines/lecturas para Sala ---
void setupLiving() {
  // Evitar “tic” al boot: pre-latch LOW y recién luego OUTPUT
  digitalWrite(PIN_RELAY_FAN, LOW);
  pinMode(PIN_RELAY_FAN, OUTPUT);
  digitalWrite(PIN_RELAY_FAN, LOW);  // activo HIGH -> OFF

  dht.begin();
  dhtLastMs = millis();
  fanLastToggleMs = millis();
}

// --- Ejecuta acción diferida (llamar en loop) ---
static inline void livingProcessDeferred() {
  if (pendingFanState != -1 && millis() >= pendingFanAtMs) {
    unsigned long now = millis();

    if (pendingFanState == 1) { // ON
      if (!livingFan && (now - fanLastToggleMs >= FAN_MIN_TOGGLE_MS)) {
        livingFan       = true;
        fanLastToggleMs = now;
        fanTurnOnMs     = now;
        digitalWrite(PIN_RELAY_FAN, HIGH); // ACTIVO HIGH
      }
      pendingFanState = -1;
    } else if (pendingFanState == 0) { // OFF
      // Si recién encendió, esperar a cumplir mínimo encendido (suaviza picos)
      bool minOnMet = (now - fanTurnOnMs >= FAN_MIN_ON_MS);
      if (livingFan && minOnMet && (now - fanLastToggleMs >= FAN_MIN_TOGGLE_MS)) {
        livingFan       = false;
        fanLastToggleMs = now;
        digitalWrite(PIN_RELAY_FAN, LOW);
        pendingFanState = -1;
      } else if (!livingFan) {
        pendingFanState = -1; // ya estaba apagado
      } else {
        // Reintenta cuando cumpla el mínimo encendido
        pendingFanAtMs = now + (FAN_MIN_ON_MS - (now - fanTurnOnMs));
      }
    }
  }
}

// --- Lazo no bloqueante de Sala (llamar desde loop()) ---
void loopLiving() {
  // 1) Ejecutar primero cualquier acción diferida desde la web
  livingProcessDeferred();

  // 2) Leer DHT de forma no bloqueante
  if (millis() - dhtLastMs >= DHT_PERIOD_MS) {
    dhtLastMs = millis();
    float t = dht.readTemperature();
    float h = dht.readHumidity();
    if (!isnan(t)) lastTempC = t;
    if (!isnan(h)) lastHum   = h;

    // 3) Control automático con histeresis (si no hay lock manual vigente)
    if (livingAuto && (millis() >= livingManualLockUntil) && !isnan(lastTempC)) {
      bool wantOn  = (lastTempC >= TEMP_ON_C);
      bool wantOff = (lastTempC <= TEMP_OFF_C);
      unsigned long now = millis();

      if (!livingFan && wantOn && (now - fanLastToggleMs >= FAN_MIN_TOGGLE_MS)) {
        livingFan       = true;
        fanLastToggleMs = now;
        fanTurnOnMs     = now;
        digitalWrite(PIN_RELAY_FAN, HIGH); // ON
      }
      if (livingFan && wantOff) {
        bool minOnMet = (now - fanTurnOnMs >= FAN_MIN_ON_MS);
        if (minOnMet && (now - fanLastToggleMs >= FAN_MIN_TOGGLE_MS)) {
          livingFan       = false;
          fanLastToggleMs = now;
          digitalWrite(PIN_RELAY_FAN, LOW); // OFF
        }
      }
    }

    // Reafirmar salida (defensivo, por si algo cambió entre lecturas)
    digitalWrite(PIN_RELAY_FAN, livingFan ? HIGH : LOW);
  }
}

// --- Endpoints requeridos por tu web ---
// /living/status -> { "tempC": 24.7, "fan": true|false, "auto": true|false }
void sendStatusLiving() {
  String js = "{\"tempC\":";
  js += isnan(lastTempC) ? "null" : String(lastTempC, 1);
  js += ",\"fan\":";   js += livingFan ? "true" : "false";
  js += ",\"auto\":";  js += livingAuto ? "true" : "false";
  js += "}";
  sendJSON_CORS(js);
}

// /living/temp -> { "tempC": 24.7 }
void sendTempLiving() {
  String js = "{\"tempC\":";
  js += isnan(lastTempC) ? "null" : String(lastTempC, 1);
  js += "}";
  sendJSON_CORS(js);
}

// Rutas (llamar en tu setupRoutes() o donde declares handlers)
void setupRoutesLiving() {
  // Estado
  server.on("/living/status", HTTP_GET, [](){ sendStatusLiving(); });
  server.on("/living/temp",   HTTP_GET, [](){ sendTempLiving();   });

  // Control manual (prioridad manual + acción diferida 400 ms)
  server.on("/living/fan/on", HTTP_GET, [](){
    livingAuto = false;
    livingManualLockUntil = millis() + MANUAL_LOCK_MS;
    pendingFanState = 1;                        // pedir ON
    pendingFanAtMs  = millis() + FAN_DEFER_MS;  // diferido 400 ms
    sendJSON_CORS("{\"ok\":true}");
  });

  server.on("/living/fan/off", HTTP_GET, [](){
    livingAuto = false;
    livingManualLockUntil = millis() + MANUAL_LOCK_MS;
    pendingFanState = 0;                        // pedir OFF
    pendingFanAtMs  = millis() + FAN_DEFER_MS;  // diferido 400 ms
    sendJSON_CORS("{\"ok\":true}");
  });

  // Auto on/off (simple y predecible)
  server.on("/living/auto/on",  HTTP_GET, [](){ livingAuto = true;  livingManualLockUntil = 0;                   sendJSON_CORS("{\"ok\":true,\"auto\":true}");  });
  server.on("/living/auto/off", HTTP_GET, [](){ livingAuto = false;                                              sendJSON_CORS("{\"ok\":true,\"auto\":false}"); });
}
// ======================= FIN — SALA (LIVING) — MÓDULO V3 =====================