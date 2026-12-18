/*
  Mini-Lenkrad für ObstacleRacer – Firmware ESP32-C3 Super Mini
  -------------------------------------------------------------
  Meldet sich gleichzeitig als
   1) Bluetooth-Gamecontroller (HID) für Windows/Android: Lenkung = X-Achse, Gas = Y, Bremse = Rz
   2) Lenkrad nach dem „Lenkrad-Protokoll“ im README von ObstacleRacer (mit Force Feedback):
    Dienst   4f520001-1e1d-4c3a-9d6b-4c656e6b7261
    Eingabe  …0002  Read/Notify  8 Byte  (Winkel, Gas, Bremse) mit 100 Hz
    Info     …0003  Read         8 Byte  (Version, max. Winkel, Funktionen)
    Befehl   …0004  Write        1 Byte  (0x01 Mitte setzen, 0x02 wackeln)
    FFB      …0005  Write        10 Byte (Rückstellkraft, Mitte, Dämpfung, Rubbeln, Stoß)

  Benötigt:
    - Arduino-ESP32-Core 3.x oder neuer (getestet: Kompilieren mit 4.0.0; Board „ESP32C3 Dev Module“, USB CDC On Boot: Enabled)
    - Bibliothek „NimBLE-Arduino“ von h2zero, Version 2.x (getestet: 2.6.0)

  Verdrahtung (wie im Schaltplan):
    GPIO3  Schleifer Lenk-Poti        GPIO4  Schleifer Abzug-Poti
    GPIO6  DRV8833 IN1 (PWM)          GPIO5  DRV8833 IN2 (PWM)
    GPIO1  Taster 1 -> GND            GPIO7  Taster 2 -> GND
    Potis außen an 3V3 und GND, Motor an OUT1/OUT2, DRV8833 VCC an 5 V (VBUS)

  Windows-Gamecontroller
  - Einstellungen → Bluetooth und Geräte → Gerät hinzufügen → Bluetooth → „OR-Lenkrad-XXXX“.
  - Danach unter „Gamecontroller einrichten“ (joy.cpl) sichtbar: X = Lenkung, Y = Gas, Rz = Bremse.
  - Force Feedback aus PC-Spielen kommt über Bluetooth nicht an; das Lenkrad hält sich dann mit
    seiner eigenen leichten Rückstellung in der Mitte. In ObstacleRacer gibt es volles Force Feedback.
  - Nach Änderungen an der HID-Beschreibung das Gerät in Windows entfernen und neu koppeln.

  Kalibrieren: am einfachsten mit Kalibrierung.ino (Mitte, Richtungen, Gas-/Bremsweg, Motor),
  danach diese Firmware aufspielen – sie liest die gespeicherten Werte.

  Erste Inbetriebnahme (ohne Kalibrier-Firmware): siehe Abschnitt EINSTELLUNGEN und die Hinweise am Ende der Datei.
*/
#include <NimBLEDevice.h>
#include <Preferences.h>
#include <esp_mac.h>
#include <NimBLEHIDDevice.h>

// ===================== EINSTELLUNGEN =====================
const int   PIN_STEER = 3, PIN_TRIG = 4, PIN_IN1 = 6, PIN_IN2 = 5;
const int   PIN_BTN1 = 1, PIN_BTN2 = 7;   // Daumentaster hinten: gegen GND, interner Pull-up
const float POT_DEG   = 270.0f;   // Drehwinkel des Potis (deins: ca. 270°)
const float MAX_DEG   = 100.0f;   // mechanischer Lenkanschlag (±100°)
// Standardwerte – werden von der Kalibrier-Firmware (Kalibrierung.ino) überschrieben, falls gespeichert
bool  STEER_INVERT = false;       // Lenkrad nach rechts muss positiven Winkel ergeben
bool  TRIG_INVERT  = false;       // Abzug ziehen muss Gas ergeben
bool  MOTOR_INVERT = false;       // Rückstellkraft muss zur Mitte drücken
const float TRIG_DEAD = 0.25f;    // Totzone Abzug: die ersten 25 % des Gas- bzw. Bremswegs zaehlen nicht
int   TRIG_FULL_G = 140;          // ADC-Schritte bis Vollgas
int   TRIG_FULL_B = 140;          // ADC-Schritte bis Vollbremse
const int   PWM_MIN = 60;         // ab hier dreht der Motor überhaupt (0–255); Wert aus Kalibrier-Test 't'
const int   PWM_MAX = 170;        // 280er (6-V-Wicklung) an 5 V: ~1,6 A beim Blockieren -> passt zum 2-A-Netzteil
                                  // Mit Multimeter prüfen: Lenkrad festhalten, Strom messen, ggf. anpassen
const float HOLD_LIMIT = 0.6f;    // Dauerkraft-Grenze: nach 0,5 s Volllast auf 60 % drosseln (Motor/Treiber kühl)
const uint32_t PWM_HZ = 20000;    // unhörbar
const float STRENGTH = 1.0f;      // Gesamtstärke aller Kräfte (0,5 … 2)
const float SPRING_GAIN = 3.0f;   // Rückstellung: volle Kraft schon bei 33 % Ausschlag
const float FRICTION_COMP = 0.30f;// Reibungskompensation: schiebt beim Lenken mit (0 = aus)
const float FC_SPEED = 20.0f;     // ab dieser Lenkgeschwindigkeit (°/s) greift sie voll
// Gegen Zittern in der Mitte
const float CENTER_DEAD = 1.5f;   // ± Grad um die Mitte ohne Rückstellkraft (v3.10: 4 -> 1,5)
const float RAMP_DEG    = 4.0f;   // v3.10: Rampe – über diese Grad nach der Totzone steigt die Mindestkraft von 0 bis zum Anlaufen des Motors
const float TORQUE_DEAD = 0.08f;  // kleinere Kräfte werden nicht ausgegeben (Motor aus)
const float VEL_DEAD    = 8.0f;   // ± °/s: darunter keine Dämpfung/Reibungskompensation (Rauschen)
const float CENTER_DAMP = 0.6f;   // v3.9: Mindest-Dämpfung um die Mitte, bremst das Überschwingen
const float CENTER_ZONE = 20.0f;  // ± Grad, in denen CENTER_DAMP gilt
const float TORQUE_HYST = 1.2f;   // Motor springt erst bei TORQUE_DEAD × 1,2 wieder an (kein Ein/Aus-Flattern)
const float RAMP_T      = 0.13f;  // v3.10: Kraft am Ende der Rampe (knapp über dem Anlaufen)
const float OUT_TAU     = 0.015f; // v3.10: Ausgang weich nachführen (15 ms), gegen Zuckeln
// Rückfall ohne Spiel (nicht verbunden oder Spiel inaktiv)
const float IDLE_SPRING = 0.5f, IDLE_DAMPER = 0.05f;
// Als Windows-Gamecontroller melden (Bluetooth HID). false = nur ObstacleRacer-Protokoll
const bool  GAMEPAD_MODE = true;
// =========================================================

#define UUID(n) "4f52000" #n "-1e1d-4c3a-9d6b-4c656e6b7261"

Preferences prefs;
NimBLECharacteristic *chIn = nullptr, *chHid = nullptr;

// HID-Beschreibung: Gamecontroller, Report 1 = 8 Tasten, X (Lenkung, 16 Bit), Y (Gas), Rz (Bremse)
static const uint8_t HID_MAP[] = {
  0x05, 0x01, 0x09, 0x05, 0xA1, 0x01, 0x85, 0x01,               // Generic Desktop, Gamepad, Report 1
  0x05, 0x09, 0x19, 0x01, 0x29, 0x08, 0x15, 0x00, 0x25, 0x01,   // 8 Tasten
  0x75, 0x01, 0x95, 0x08, 0x81, 0x02,
  0x05, 0x01, 0x09, 0x30, 0x16, 0x01, 0x80, 0x26, 0xFF, 0x7F,   // X: −32767 … 32767
  0x75, 0x10, 0x95, 0x01, 0x81, 0x02,
  0x09, 0x31, 0x09, 0x35, 0x15, 0x00, 0x26, 0xFF, 0x00,         // Y (Gas), Rz (Bremse): 0 … 255
  0x75, 0x08, 0x95, 0x02, 0x81, 0x02,
  0xC0
};
volatile bool connected = false;
volatile bool hidSub = false, encrypted = false;   // Diagnose Windows-Gamepad

int cSteer = 2048, cTrig = 2048;
bool calibrated = false;

float angDeg = 0, angVel = 0;     // gefiltert, Grad und Grad/s
uint8_t gasU8 = 0, brkU8 = 0, seq = 0, btns = 0;

struct Ffb {
  float spring = 0, center = 0, damper = 0, rumble = 0, jolt = 0;
  uint8_t hz = 0, joltId = 0, flags = 0;
  uint32_t t = 0;                 // millis() des letzten Pakets
  bool have = false;
} ffb;
uint32_t joltUntil = 0; float joltVal = 0;
uint32_t wiggleUntil = 0;
volatile bool wantCenter = false, wantWiggle = false;

// ---------- Hilfen ----------
int readAvg(int pin) { int s = 0; for (int i = 0; i < 8; i++) s += analogRead(pin); return s / 8; }
static inline float clampf(float v, float a, float b) { return v < a ? a : v > b ? b : v; }
static inline float s8(uint8_t b) { return (int8_t)b / 127.0f; }

void calibrate() {
  cSteer = readAvg(PIN_STEER);
  cTrig  = readAvg(PIN_TRIG);
  prefs.putInt("cs", cSteer); prefs.putInt("ct", cTrig);
  calibrated = true;
  angDeg = 0; angVel = 0;
}

// DRV8833 im „Slow Decay“: ein Eingang fest HIGH, der andere invertiert getaktet.
// Gibt bei Teillast deutlich mehr Drehmoment als „Fast Decay“. Bei 0 freilaufend (beide LOW).
void motor(float t, bool hold = false) {   // t: −1 … 1, positiv = Lenkrad nach rechts; hold = in der Mitte kurzschließen (bremst)
  if (MOTOR_INVERT) t = -t;
  static bool on = false;                       // Hysterese gegen Flattern um die Schwelle
  float thr = on ? TORQUE_DEAD : TORQUE_DEAD * TORQUE_HYST;
  if (fabsf(t) < thr) { on = false; int v = hold ? 255 : 0; ledcWrite(PIN_IN1, v); ledcWrite(PIN_IN2, v); return; }
  on = true;
  float u = (fminf(fabsf(t), 1.0f) - TORQUE_DEAD) / (1.0f - TORQUE_DEAD);   // weich ab der Totzone
  int duty = PWM_MIN + (int)(u * (PWM_MAX - PWM_MIN));
  if (duty > 255) duty = 255;
  if (t > 0) { ledcWrite(PIN_IN1, 255); ledcWrite(PIN_IN2, 255 - duty); }
  else       { ledcWrite(PIN_IN1, 255 - duty); ledcWrite(PIN_IN2, 255); }
}

// ---------- BLE ----------
class SrvCB : public NimBLEServerCallbacks {
  void onConnect(NimBLEServer *s, NimBLEConnInfo &ci) override {
    connected = true; ffb.have = false;
    s->updateConnParams(ci.getConnHandle(), 6, 12, 0, 300);   // 7,5–15 ms
  }
  void onAuthenticationComplete(NimBLEConnInfo &ci) override {
    encrypted = ci.isEncrypted();
    Serial.printf("Kopplung: %s, gebunden: %s\n", ci.isEncrypted() ? "verschluesselt" : "NICHT verschluesselt", ci.isBonded() ? "ja" : "nein");
  }
  void onDisconnect(NimBLEServer *s, NimBLEConnInfo &ci, int reason) override {
    connected = false; ffb.have = false; hidSub = false; encrypted = false;
    Serial.printf("Getrennt (Grund %d)\n", reason);
    NimBLEDevice::startAdvertising();
  }
};

class HidCB : public NimBLECharacteristicCallbacks {
  void onSubscribe(NimBLECharacteristic *c, NimBLEConnInfo &ci, uint16_t v) override {
    hidSub = v & 1;
    Serial.printf("Gamepad-Daten %s\n", hidSub ? "abonniert (Windows liest jetzt mit)" : "abbestellt");
  }
};

class CmdCB : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic *c, NimBLEConnInfo &ci) override {
    NimBLEAttValue v = c->getValue();
    if (v.length() < 1) return;
    if (v[0] == 0x01) wantCenter = true;
    if (v[0] == 0x02) wantWiggle = true;
  }
};

class FfbCB : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic *c, NimBLEConnInfo &ci) override {
    NimBLEAttValue v = c->getValue();
    if (v.length() < 10 || v[0] != 1) return;
    ffb.spring = v[2] / 255.0f;
    ffb.center = s8(v[3]);
    ffb.damper = v[4] / 255.0f;
    ffb.rumble = v[5] / 255.0f;
    ffb.hz     = v[6];
    ffb.flags  = v[9];
    if (ffb.have && v[8] != ffb.joltId && v[7] != 0) {     // neuer Stoß
      joltVal = s8(v[7]); joltUntil = millis() + 70;
    }
    ffb.joltId = v[8];
    ffb.t = millis(); ffb.have = true;
  }
};

void setupBle() {
  uint8_t mac[6]; esp_read_mac(mac, ESP_MAC_BT);
  char name[24]; snprintf(name, sizeof(name), "OR-Lenkrad-%02X%02X", mac[4], mac[5]);
  NimBLEDevice::init(name);
  NimBLEDevice::setPower(ESP_PWR_LVL_P9);
  // Windows koppelt HID-Geräte nur verschlüsselt: Bonding, „Just Works“ ohne PIN
  NimBLEDevice::setSecurityAuth(true, false, false);   // wie bewährte ESP32-Gamepads: Bonding, ohne PIN
  NimBLEDevice::setSecurityIOCap(BLE_HS_IO_NO_INPUT_OUTPUT);
  // v3.11: A + B beim Einschalten gedrückt halten -> alle Kopplungen löschen (danach in Windows neu koppeln)
  pinMode(PIN_BTN1, INPUT_PULLUP); pinMode(PIN_BTN2, INPUT_PULLUP); delay(20);
  if (digitalRead(PIN_BTN1) == LOW && digitalRead(PIN_BTN2) == LOW) {
    NimBLEDevice::deleteAllBonds();
    Serial.println(">> Alle Bluetooth-Kopplungen geloescht");
  }
  Serial.printf(">> Bluetooth-Name: %s, gespeicherte Kopplungen: %d\n", name, NimBLEDevice::getNumBonds());
  NimBLEServer *srv = NimBLEDevice::createServer();
  srv->setCallbacks(new SrvCB());
  if (GAMEPAD_MODE) {
    NimBLEHIDDevice *hid = new NimBLEHIDDevice(srv);
    hid->setManufacturer("Mini-Lenkrad");
    hid->setPnp(0x02, 0xE502, 0xA111, 0x0100);
    hid->setHidInfo(0x00, 0x01);
    hid->setReportMap((uint8_t *)HID_MAP, sizeof(HID_MAP));
    chHid = hid->getInputReport(1);
    chHid->setCallbacks(new HidCB());
    hid->setBatteryLevel(100);
  }
  NimBLEService *svc = srv->createService(UUID(1));

  chIn = svc->createCharacteristic(UUID(2), NIMBLE_PROPERTY::READ | NIMBLE_PROPERTY::NOTIFY);
  uint8_t zero[8] = {1, 0, 0, 0, 0, 0, 0, 0}; chIn->setValue(zero, 8);

  NimBLECharacteristic *chInfo = svc->createCharacteristic(UUID(3), NIMBLE_PROPERTY::READ);
  uint8_t info[8] = {1, (uint8_t)MAX_DEG, 0x01, 0, 0, 0, 0, 0}; chInfo->setValue(info, 8);

  NimBLECharacteristic *chCmd = svc->createCharacteristic(UUID(4), NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR);
  chCmd->setCallbacks(new CmdCB());

  NimBLECharacteristic *chFfb = svc->createCharacteristic(UUID(5), NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR);
  chFfb->setCallbacks(new FfbCB());

  NimBLEAdvertising *adv = NimBLEDevice::getAdvertising();
  NimBLEAdvertisementData ad, sr;
  ad.setFlags(BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP);
  if (GAMEPAD_MODE) { ad.setAppearance(HID_GAMEPAD); ad.addServiceUUID(NimBLEUUID((uint16_t)0x1812)); }  // Gamepad, HID-Dienst
  ad.addServiceUUID(NimBLEUUID(UUID(1)));
  sr.setName(name);
  adv->setAdvertisementData(ad);
  adv->setScanResponseData(sr);
  adv->start();
  Serial.printf("BLE bereit als %s\n", name);
}

// ---------- Setup / Loop ----------
void setup() {
  Serial.begin(115200);
  analogReadResolution(12);
  pinMode(PIN_BTN1, INPUT_PULLUP); pinMode(PIN_BTN2, INPUT_PULLUP);
  ledcAttach(PIN_IN1, PWM_HZ, 8);
  ledcAttach(PIN_IN2, PWM_HZ, 8);
  motor(0);
  prefs.begin("lenkrad", false);
  if (prefs.isKey("cs")) { cSteer = prefs.getInt("cs"); cTrig = prefs.getInt("ct"); calibrated = true; }
  else { delay(300); calibrate(); }        // erster Start: aktuelle Stellung = Mitte
  STEER_INVERT = prefs.getBool("sinv", STEER_INVERT); TRIG_INVERT = prefs.getBool("tinv", TRIG_INVERT);
  MOTOR_INVERT = prefs.getBool("minv", MOTOR_INVERT);
  TRIG_FULL_G = prefs.getInt("tgf", TRIG_FULL_G); TRIG_FULL_B = prefs.getInt("tbf", TRIG_FULL_B);
  setupBle();
}

void loop() {
  static uint32_t tCtl = 0, tTx = 0, tLog = 0;
  static uint8_t lastTx[8] = {0};
  uint32_t nowUs = micros(), nowMs = millis();
  if (nowUs - tCtl < 1000) return;          // Regelung mit 1 kHz
  float dt = (nowUs - tCtl) / 1e6f; if (dt > 0.01f) dt = 0.01f; tCtl = nowUs;

  if (wantCenter) { wantCenter = false; calibrate(); }
  if (wantWiggle) { wantWiggle = false; wiggleUntil = nowMs + 360; }

  // --- Potis lesen ---
  float sgn = STEER_INVERT ? -1.f : 1.f;
  float a = sgn * (readAvg(PIN_STEER) - cSteer) * POT_DEG / 4095.0f;
  float aOld = angDeg;
  angDeg += (a - angDeg) * 0.2f;                                // etwas stärker gefiltert
  angVel += ((angDeg - aOld) / dt - angVel) * 0.05f;
  float vel = fabsf(angVel) < VEL_DEAD ? 0 : angVel - (angVel > 0 ? VEL_DEAD : -VEL_DEAD);
  int d = readAvg(PIN_TRIG) - cTrig; if (TRIG_INVERT) d = -d;
  float g = d > 0 ? ((float)d / max(1, TRIG_FULL_G) - TRIG_DEAD) / (1.0f - TRIG_DEAD) : 0;   // 25 % Totzone, danach 0..1
  float b = d < 0 ? ((float)-d / max(1, TRIG_FULL_B) - TRIG_DEAD) / (1.0f - TRIG_DEAD) : 0;
  gasU8 = (uint8_t)(clampf(g, 0, 1) * 255); brkU8 = (uint8_t)(clampf(b, 0, 1) * 255);
  { // Taster entprellen (5 ms stabil)
    static uint8_t raw = 0, cnt = 0;
    uint8_t r = (digitalRead(PIN_BTN1) == LOW ? 1 : 0) | (digitalRead(PIN_BTN2) == LOW ? 2 : 0);
    if (r != raw) { raw = r; cnt = 0; } else if (cnt < 5 && ++cnt == 5) btns = raw;
  }

  // --- Kräfte ---
  bool live = connected && ffb.have && (nowMs - ffb.t < 500) && (ffb.flags & 1);
  float spring = live ? ffb.spring : IDLE_SPRING, center = live ? ffb.center : 0;
  float damper = live ? ffb.damper : IDLE_DAMPER;
  if (fabsf(angDeg) < CENTER_ZONE) damper = fmaxf(damper, CENTER_DAMP);   // v3.9: um die Mitte nicht überschwingen
  float ad = fabsf(angDeg) < CENTER_DEAD ? 0 : angDeg - (angDeg > 0 ? CENTER_DEAD : -CENTER_DEAD);
  float x = ad / MAX_DEG;                                       // −1 … 1, mit Totpunkt
  float t = spring * SPRING_GAIN * (center - x)                 // Rückstellung
          - damper * vel / 600.0f;                              // Dämpfung
  // v3.10 Rampe: kurz nach der Totzone eine Mindestkraft, die gleichmäßig auf RAMP_T steigt,
  // damit der Motor auch kleine Auslenkungen sicher bis zur Mitte zurückholt
  if (spring > 0.05f && ad != 0 && center == 0)
    t += (ad > 0 ? -1.f : 1.f) * RAMP_T * clampf(fabsf(ad) / RAMP_DEG, 0, 1);
  // Reibungskompensation: in Lenkrichtung mitschieben, damit Getriebe und Motor leichter laufen
  // v3.9: nur wenn vom Fahrer NACH AUSSEN gelenkt wird – beim Zurücklaufen zur Mitte würde sie das Lenkrad überschwingen lassen
  if (FRICTION_COMP > 0 && !(live && (ffb.flags & 2)) && vel * angDeg > 0 && fabsf(angDeg) > CENTER_DEAD)
    t += FRICTION_COMP * clampf(vel / FC_SPEED, -1, 1);
  if (live && ffb.rumble > 0 && ffb.hz > 0) {                   // Rubbeln (Rechteck)
    bool ph = ((uint32_t)((uint64_t)nowUs * ffb.hz * 2 / 1000000ULL)) & 1;
    t += (ph ? 1 : -1) * ffb.rumble * 0.6f;
  }
  if (nowMs < joltUntil) t += joltVal;                          // Stoß
  if (nowMs < wiggleUntil) t += (((wiggleUntil - nowMs) / 90) & 1) ? 0.7f : -0.7f;
  float lim = MAX_DEG - 6;                                      // weicher Anschlag vor dem mechanischen
  if (fabsf(angDeg) > lim) t -= (angDeg > 0 ? 1 : -1) * (fabsf(angDeg) - lim) / 6.0f * 0.8f;
  // Volllast nur kurz (Stöße), danach drosseln
  static float load = 0;
  float tc = clampf(t * STRENGTH, -1, 1);
  load += ((fabsf(tc) > HOLD_LIMIT ? 1.0f : 0.0f) - load) * (dt / 0.5f);
  if (load > 0.8f) tc = clampf(tc, -HOLD_LIMIT, HOLD_LIMIT);
  static float tf = 0;                                          // v3.10: weich nachführen
  bool fx = (live && ffb.rumble > 0) || nowMs < joltUntil || nowMs < wiggleUntil;
  tf = fx ? tc : tf + (tc - tf) * clampf(dt / OUT_TAU, 0, 1);  // Effekte ungefiltert
  motor(tf, fabsf(angDeg) < CENTER_DEAD && fabsf(vel) < 30.0f);

  // --- Senden (100 Hz, bei Änderung; sonst alle 50 ms) ---
  if (connected && nowMs - tTx >= 10) {
    int16_t cdeg = (int16_t)clampf(angDeg * 100.0f, -18000, 18000);
    uint8_t p[8] = {1, 0, (uint8_t)(cdeg & 0xFF), (uint8_t)(cdeg >> 8), gasU8, brkU8, btns, (uint8_t)(calibrated ? 1 : 0)};
    bool changed = memcmp(p + 2, lastTx + 2, 6) != 0;
    if (changed || nowMs - tTx >= 50) {
      p[1] = seq++; memcpy(lastTx, p, 8);
      chIn->setValue(p, 8); chIn->notify();
      if (chHid) {   // Gamecontroller-Report: Tasten, X, Y (Gas), Rz (Bremse)
        int16_t x = (int16_t)clampf(angDeg / MAX_DEG * 32767.0f, -32767, 32767);
        uint8_t r[5] = {btns, (uint8_t)(x & 0xFF), (uint8_t)((uint16_t)x >> 8), gasU8, brkU8};
        chHid->setValue(r, 5); chHid->notify();
      }
      tTx = nowMs;
    }
  }

  if (nowMs - tLog > 500) {      // Kontrolle im seriellen Monitor
    tLog = nowMs;
    Serial.printf("Winkel %6.1f°  Gas %3u  Bremse %3u  Taster %d%d  %s  FFB %s  Gamepad %s\n", angDeg, gasU8, brkU8, btns & 1, (btns >> 1) & 1,
                  connected ? "verbunden" : "wartet", live ? "aktiv" : "aus",
                  !GAMEPAD_MODE ? "aus" : hidSub ? "sendet" : encrypted ? "nicht abonniert" : "nicht gekoppelt");
  }
}

/*
  Erste Inbetriebnahme
  1. Beim allerersten Start Lenkrad gerade halten und Abzug loslassen: das ist die Mitte.
     Später neu setzen: in der Spiel-Lobby „Mitte setzen“.
  2. Seriellen Monitor (115200) öffnen:
     - Lenkrad nach rechts → Winkel positiv? Sonst STEER_INVERT = true.
     - Abzug ziehen → Gas steigt? Sonst TRIG_INVERT = true.
       Bleibt Gas unter 255 bei vollem Zug: TRIG_FULL_G verkleinern.
  3. Lenkrad loslassen, nachdem du es ausgelenkt hast: Es muss zur Mitte zurückdrehen.
     Drückt es nach außen → MOTOR_INVERT = true. (Vorsicht: dann kurz USB abziehen.)
  4. Kraft zu stark/schwach → PWM_MAX. Brummt in der Mitte → PWM_MIN etwas senken.
*/
