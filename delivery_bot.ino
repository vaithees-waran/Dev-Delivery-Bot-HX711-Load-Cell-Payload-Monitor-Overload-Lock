/*************************************************************************
 *  LinkX Delivery Bot — HX711 Load-Cell Payload Monitor + Overload Lock
 *  Board   : Gbro STEM AI Robotics ESP32-S3 (LinkX Dev Board)
 *
 *  FEATURES
 *   - AP dashboard @ 192.168.4.1, WebSocket live weight + drive control
 *   - HX711 load-cell reading with on-dashboard Tare + known-weight
 *     calibration flow (factor persisted to LittleFS across reboots)
 *   - Overload protection: motors auto-lock above a configurable
 *     threshold, with an explicit "Force Override" escape hatch
 *   - RGB status (green/blue/amber/purple) + buzzer overload alarm
 *   - Event logging to LittleFS + OTA updates
 *
 *  LIBRARIES REQUIRED: ESPAsyncWebServer, AsyncTCP, ArduinoJson, LittleFS,
 *                       ArduinoOTA, HX711 (by bogde)
 *  SETUP: Upload /data to LittleFS BEFORE flashing this sketch.
 *
 *  WIRING (HX711 + load cell):
 *   HX711 VCC -> 5V   HX711 GND -> GND
 *   HX711 DT  -> GPIO39   HX711 SCK -> GPIO40
 *   Load cell 4 wires -> HX711 E+/E-/A+/A- per your cell's color code
 *************************************************************************/

#include <WiFi.h>
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>
#include <ArduinoJson.h>
#include <LittleFS.h>
#include <ArduinoOTA.h>
#include <HX711.h>

// ================= WIFI CONFIG =================
const char* AP_SSID     = "LinkX-DeliveryBot";
const char* AP_PASSWORD = "12345678";
const char* STA_SSID     = "";
const char* STA_PASSWORD = "";

// ================= MOTOR PINS =================
#define IN1 11
#define IN2 10
#define PWMA 12
#define IN3 46
#define IN4 13
#define PWMB 3

// ================= RGB + BUZZER =================
#define RED_PIN   45
#define GREEN_PIN 48
#define BLUE_PIN  47
#define BUZZER    14

// ================= LOAD CELL =================
#define LOADCELL_DOUT 39
#define LOADCELL_SCK  40

const int pwmFreq = 5000;
const int pwmResolution = 8;
const float OVERLOAD_HYSTERESIS_G = 50.0;   // avoid lock/unlock flicker at the threshold edge

HX711 scale;
float calibrationFactor = 1.0;
float currentWeight = 0;
bool  loadCellReady = false;

// ================= STATE =================
AsyncWebServer server(80);
AsyncWebSocket ws("/ws");

float overloadThreshold = 2000.0;   // grams
bool  locked = false;
bool  forceOverride = false;
String currentMotion = "stop";

unsigned long lastCmdTime = 0;
const unsigned long DEADMAN_MS = 800;
unsigned long lastSensorPoll = 0;
const unsigned long SENSOR_INTERVAL_MS = 200;
unsigned long lastBroadcast = 0;
const unsigned long BROADCAST_INTERVAL_MS = 300;

// ================= RGB / BUZZER =================
void setRGB(int r,int g,int b){ ledcWrite(RED_PIN,r); ledcWrite(GREEN_PIN,g); ledcWrite(BLUE_PIN,b); }
void rgbIdle(){ setRGB(0,60,0); }
void rgbMoving(){ setRGB(0,0,80); }
void rgbOverload(){ setRGB(150,90,0); }   // amber
void rgbBoot(){ setRGB(80,0,80); }
void beep(int times,int onMs,int offMs){
  for(int i=0;i<times;i++){ digitalWrite(BUZZER,HIGH); delay(onMs); digitalWrite(BUZZER,LOW); if(i<times-1) delay(offMs); }
}

// ================= MOTOR FUNCTIONS =================
void motorForward(){ digitalWrite(IN1,HIGH);digitalWrite(IN2,LOW);digitalWrite(IN3,HIGH);digitalWrite(IN4,LOW); ledcWrite(PWMA,255);ledcWrite(PWMB,255); }
void motorBackward(){ digitalWrite(IN1,LOW);digitalWrite(IN2,HIGH);digitalWrite(IN3,LOW);digitalWrite(IN4,HIGH); ledcWrite(PWMA,255);ledcWrite(PWMB,255); }
void motorLeft(){ digitalWrite(IN1,LOW);digitalWrite(IN2,HIGH);digitalWrite(IN3,HIGH);digitalWrite(IN4,LOW); ledcWrite(PWMA,255);ledcWrite(PWMB,255); }
void motorRight(){ digitalWrite(IN1,HIGH);digitalWrite(IN2,LOW);digitalWrite(IN3,LOW);digitalWrite(IN4,HIGH); ledcWrite(PWMA,255);ledcWrite(PWMB,255); }
void motorStop(){ digitalWrite(IN1,LOW);digitalWrite(IN2,LOW);digitalWrite(IN3,LOW);digitalWrite(IN4,LOW); ledcWrite(PWMA,0);ledcWrite(PWMB,0); }

void applyMotion(const String &cmd){
  if(locked && !forceOverride && cmd != "stop"){
    return;   // refuse to move while overloaded, unless override is set
  }
  currentMotion = cmd;
  lastCmdTime = millis();
  if(cmd=="forward") motorForward();
  else if(cmd=="backward") motorBackward();
  else if(cmd=="left") motorLeft();
  else if(cmd=="right") motorRight();
  else motorStop();
}

// ================= LOGGING =================
void logEvent(const String &text){
  File f = LittleFS.open("/log.csv","a");
  if(!f) return;
  if(f.size() > 200000){
    f.close();
    LittleFS.remove("/log_old.csv");
    LittleFS.rename("/log.csv","/log_old.csv");
    f = LittleFS.open("/log.csv","a");
  }
  f.printf("%lu,%s\n", millis(), text.c_str());
  f.close();
}
void broadcastEvent(const String &text){
  logEvent(text);
  StaticJsonDocument<128> doc;
  doc["event"] = text;
  String out; serializeJson(doc, out);
  ws.textAll(out);
}

// ================= CALIBRATION PERSISTENCE =================
void saveCalibration(float factor){
  File f = LittleFS.open("/calibration.txt","w");
  if(f){ f.println(factor, 6); f.close(); }
}
void loadCalibration(){
  if(LittleFS.exists("/calibration.txt")){
    File f = LittleFS.open("/calibration.txt","r");
    if(f){
      String line = f.readStringUntil('\n');
      float v = line.toFloat();
      if(v != 0) calibrationFactor = v;
      f.close();
    }
  }
}

// ================= WEBSOCKET =================
void handleWsMessage(AsyncWebSocketClient *client, void *arg, uint8_t *data, size_t len){
  AwsFrameInfo *info = (AwsFrameInfo*)arg;
  if(!(info->final && info->index==0 && info->len==len && info->opcode==WS_TEXT)) return;

  StaticJsonDocument<192> doc;
  if(deserializeJson(doc, data, len)) return;
  const char* cmd = doc["cmd"] | "";

  if(!strcmp(cmd,"forward")||!strcmp(cmd,"backward")||!strcmp(cmd,"left")||!strcmp(cmd,"right")||!strcmp(cmd,"stop")){
    applyMotion(String(cmd));
  } else if(!strcmp(cmd,"setThreshold")){
    overloadThreshold = doc["value"] | 2000;
    broadcastEvent("Overload threshold set to " + String((int)overloadThreshold) + "g");
  } else if(!strcmp(cmd,"setOverride")){
    forceOverride = doc["value"] | false;
    broadcastEvent(forceOverride ? "Force override ENABLED - locking disabled" : "Force override disabled");
  } else if(!strcmp(cmd,"tare")){
    if(loadCellReady){
      scale.tare();
      broadcastEvent("Load cell tared (zeroed)");
    }
  } else if(!strcmp(cmd,"calibrate")){
    float knownWeight = doc["value"] | 0.0;
    if(knownWeight <= 0 || !loadCellReady){
      broadcastEvent("Calibration failed: invalid weight or sensor not ready");
      return;
    }
    long raw = scale.get_value(10);   // averaged raw reading (already tare-offset)
    if(raw == 0){
      broadcastEvent("Calibration failed: raw reading was zero, retare and retry");
      return;
    }
    calibrationFactor = raw / knownWeight;
    scale.set_scale(calibrationFactor);
    saveCalibration(calibrationFactor);
    broadcastEvent("Calibrated with " + String(knownWeight,0) + "g reference -> factor " + String(calibrationFactor,3));
  }
}
void onWsEvent(AsyncWebSocket *server, AsyncWebSocketClient *client, AwsEventType type, void *arg, uint8_t *data, size_t len){
  if(type == WS_EVT_DATA) handleWsMessage(client, arg, data, len);
}

// ================= SETUP =================
void setup(){
  Serial.begin(115200);
  delay(200);

  pinMode(IN1,OUTPUT); pinMode(IN2,OUTPUT); pinMode(IN3,OUTPUT); pinMode(IN4,OUTPUT);
  pinMode(BUZZER,OUTPUT);

  ledcAttach(PWMA,pwmFreq,pwmResolution);
  ledcAttach(PWMB,pwmFreq,pwmResolution);
  ledcAttach(RED_PIN,pwmFreq,pwmResolution);
  ledcAttach(GREEN_PIN,pwmFreq,pwmResolution);
  ledcAttach(BLUE_PIN,pwmFreq,pwmResolution);

  rgbBoot();
  motorStop();

  if(!LittleFS.begin(true)){
    Serial.println("[ERR] LittleFS mount failed");
  } else if(!LittleFS.exists("/log.csv")){
    File f = LittleFS.open("/log.csv","w");
    if(f){ f.println("millis,event"); f.close(); }
  }
  loadCalibration();

  // ---- Load cell init ----
  scale.begin(LOADCELL_DOUT, LOADCELL_SCK);
  if(scale.wait_ready_timeout(1000)){
    scale.set_scale(calibrationFactor);
    scale.tare();
    loadCellReady = true;
    Serial.println("[HX711] ready");
  } else {
    Serial.println("[ERR] HX711 not responding - check wiring");
  }

  // ---- WiFi ----
  WiFi.mode(strlen(STA_SSID) ? WIFI_AP_STA : WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASSWORD);
  Serial.print("[AP] IP: "); Serial.println(WiFi.softAPIP());
  if(strlen(STA_SSID)){
    WiFi.begin(STA_SSID, STA_PASSWORD);
    unsigned long start = millis();
    while(WiFi.status()!=WL_CONNECTED && millis()-start<8000) delay(300);
  }

  server.serveStatic("/", LittleFS, "/").setDefaultFile("index.html");
  server.serveStatic("/log.csv", LittleFS, "/log.csv");
  server.onNotFound([](AsyncWebServerRequest *r){ r->send(404,"text/plain","Not found"); });
  ws.onEvent(onWsEvent);
  server.addHandler(&ws);
  server.begin();

  ArduinoOTA.setHostname("linkx-deliverybot");
  ArduinoOTA.onStart([](){ rgbBoot(); });
  ArduinoOTA.begin();

  beep(2,60,80);
  rgbIdle();
  logEvent("Boot complete");
  Serial.println("Connect to WiFi \"LinkX-DeliveryBot\" and open http://192.168.4.1");
}

// ================= LOOP =================
void loop(){
  ArduinoOTA.handle();
  ws.cleanupClients();
  unsigned long now = millis();

  // --- Load cell poll ---
  if(now - lastSensorPoll >= SENSOR_INTERVAL_MS){
    lastSensorPoll = now;
    if(loadCellReady && scale.is_ready()){
      currentWeight = scale.get_units(3);
      if(currentWeight < 0) currentWeight = 0;   // ignore small negative noise near zero
    }

    bool wasLocked = locked;
    if(!locked && currentWeight > overloadThreshold){
      locked = true;
    } else if(locked && currentWeight < (overloadThreshold - OVERLOAD_HYSTERESIS_G)){
      locked = false;
    }

    if(locked && !wasLocked){
      applyMotion("stop");   // force stop the instant overload triggers, bypassing override check on the stop call
      rgbOverload();
      beep(4,100,100);
      broadcastEvent("OVERLOAD: " + String(currentWeight,0) + "g exceeds " + String((int)overloadThreshold) + "g limit — motors locked");
    } else if(!locked && wasLocked){
      broadcastEvent("Overload cleared, motors unlocked");
    }
  }

  // --- Dead-man safety ---
  if(currentMotion != "stop" && (now - lastCmdTime > DEADMAN_MS)){
    applyMotion("stop");
  }

  // --- RGB idle/moving (only if not overloaded) ---
  if(!locked){
    if(currentMotion == "stop") rgbIdle(); else rgbMoving();
  }

  // --- Broadcast state ---
  if(now - lastBroadcast >= BROADCAST_INTERVAL_MS){
    lastBroadcast = now;
    StaticJsonDocument<192> doc;
    doc["weight"] = (int)currentWeight;
    doc["locked"] = locked;
    doc["override"] = forceOverride;
    doc["motion"] = currentMotion;
    String out; serializeJson(doc, out);
    ws.textAll(out);
  }
}
