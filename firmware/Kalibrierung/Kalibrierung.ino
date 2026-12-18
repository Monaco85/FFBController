/*
  Mini-Lenkrad – Kalibrier-Firmware (ESP32-C3 Super Mini)
  -------------------------------------------------------
  Serieller Monitor: 115200 Baud, Zeilenende „Neue Zeile“. Befehl eintippen + Enter.

    m   Mitte speichern       (Lenkrad gerade halten, Abzug loslassen)
    r   Lenkrichtung lernen   (Lenkrad ganz nach RECHTS drehen und halten)
    g   Gasweg lernen         (Abzug ganz ZIEHEN und halten)
    b   Bremsweg lernen       (Abzug ganz DRÜCKEN und halten)
    t   Motortest             (dreht kurz von selbst, erkennt die Motorrichtung)
    f   Rückstellung testen   (5 s Feder zur Mitte mit den gelernten Werten)
    k   Tastertest            (10 s, zählt Taster A und B)
    s   alles speichern       (danach MiniLenkrad.ino aufspielen)
    l   Live-Anzeige an/aus
    x   gespeicherte Werte löschen
    h   Hilfe

  Reihenfolge: m → r → g → b → t → f → k → s
  Gespeichert wird im selben Speicher („lenkrad“), den MiniLenkrad.ino beim Start liest.
*/
#include <Preferences.h>

const int PIN_STEER = 3, PIN_TRIG = 4, PIN_IN1 = 6, PIN_IN2 = 5;
const int PIN_BTN1 = 1, PIN_BTN2 = 7;   // Daumentaster A / B gegen GND
const float TRIG_DEAD = 0.25f;          // wie in MiniLenkrad.ino
const float POT_DEG = 270.0f, MAX_DEG = 100.0f;

Preferences prefs;
int cs = 2048, ct = 2048;          // Mitte Lenkung / Abzug (ADC)
bool sinv = false, tinv = false, minv = false;
int tgf = 140, tbf = 140;          // ADC-Schritte bis Vollgas / Vollbremse
bool haveCenter = false, live = true;

int readAvg(int pin, int n = 32) { long s = 0; for (int i = 0; i < n; i++) s += analogRead(pin); return s / n; }
float angle() { return (sinv ? -1 : 1) * (readAvg(PIN_STEER, 8) - cs) * POT_DEG / 4095.0f; }

void motor(float t) {               // −1 … 1, positiv = nach rechts (nach Kalibrierung)
  if (minv) t = -t;
  int d = (int)(fabsf(t) * 255); if (d > 255) d = 255;
  if (fabsf(t) < 0.01f) { ledcWrite(PIN_IN1, 0); ledcWrite(PIN_IN2, 0); return; }
  if (t > 0) { ledcWrite(PIN_IN1, 255); ledcWrite(PIN_IN2, 255 - d); } else { ledcWrite(PIN_IN1, 255 - d); ledcWrite(PIN_IN2, 255); }   // Slow Decay
}

void help() {
  Serial.println();
  Serial.println(F("=== Mini-Lenkrad Kalibrierung ==="));
  Serial.println(F(" m  Mitte speichern (Lenkrad gerade, Abzug los)"));
  Serial.println(F(" r  Lenkrichtung (Lenkrad ganz nach RECHTS halten)"));
  Serial.println(F(" g  Gasweg (Abzug ganz ZIEHEN halten)"));
  Serial.println(F(" b  Bremsweg (Abzug ganz DRUECKEN halten)"));
  Serial.println(F(" t  Motortest (Lenkrad loslassen!)"));
  Serial.println(F(" f  Rueckstellung 5 s testen"));
  Serial.println(F(" k  Tastertest 10 s (A und B druecken)"));
  Serial.println(F(" s  speichern     l  Live an/aus     x  loeschen     h  Hilfe"));
  Serial.println(F(" Reihenfolge: m, r, g, b, t, f, k, s"));
  Serial.println();
}

void summary() {
  Serial.printf("Mitte Lenkung %d, Mitte Abzug %d | Lenkung %s, Abzug %s, Motor %s | Gasweg %d, Bremsweg %d\n",
                cs, ct, sinv ? "invertiert" : "normal", tinv ? "invertiert" : "normal", minv ? "invertiert" : "normal", tgf, tbf);
}

void cmdCenter() {
  cs = readAvg(PIN_STEER, 64); ct = readAvg(PIN_TRIG, 64); haveCenter = true;
  Serial.printf(">> Mitte: Lenkung %d, Abzug %d\n", cs, ct);
  if (cs < 600 || cs > 3500) Serial.println(F("   Achtung: Lenk-Poti steht weit am Rand. Poti in Mittelstellung montieren!"));
  if (ct < 600 || ct > 3500) Serial.println(F("   Achtung: Abzug-Poti steht weit am Rand. Poti in Mittelstellung montieren!"));
}

void cmdRight() {
  if (!haveCenter) { Serial.println(F(">> Erst 'm' (Mitte)!")); return; }
  int d = readAvg(PIN_STEER, 64) - cs;
  float deg = fabsf(d * POT_DEG / 4095.0f);
  if (deg < 20) { Serial.printf(">> Nur %.0f° Ausschlag – Lenkrad weiter nach rechts drehen und nochmal 'r'.\n", deg); return; }
  sinv = d < 0;
  Serial.printf(">> Rechts = %.0f°, Lenkung %s\n", deg, sinv ? "invertiert" : "normal");
}

void cmdTrig(bool gas) {
  if (!haveCenter) { Serial.println(F(">> Erst 'm' (Mitte)!")); return; }
  int d = readAvg(PIN_TRIG, 64) - ct;
  if (abs(d) < 30) { Serial.printf(">> Nur %d Schritte – Abzug ganz %s und nochmal.\n", abs(d), gas ? "ziehen" : "druecken"); return; }
  if (gas) { tinv = d < 0; tgf = abs(d) * 9 / 10; Serial.printf(">> Gasweg %d Schritte (%.1f°), Abzug %s\n", abs(d), abs(d) * POT_DEG / 4095.0f, tinv ? "invertiert" : "normal"); }
  else {
    bool ok = tinv ? d > 0 : d < 0;
    if (!ok) { Serial.println(F(">> Bremse zeigt in dieselbe Richtung wie Gas. Erst 'g' mit gezogenem Abzug, dann 'b' gedrueckt.")); return; }
    tbf = abs(d) * 9 / 10; Serial.printf(">> Bremsweg %d Schritte (%.1f°)\n", abs(d), abs(d) * POT_DEG / 4095.0f);
  }
}

void cmdMotor() {
  if (!haveCenter) { Serial.println(F(">> Erst 'm' (Mitte)!")); return; }
  Serial.println(F(">> Motortest: Lenkrad LOSLASSEN ..."));
  delay(1500);
  bool old = minv; minv = false;
  float a0 = angle(); float pmax = 0;
  for (int p = 70; p <= 200; p += 10) {         // langsam steigern, bis es sich bewegt
    motor(p / 255.0f); delay(120); motor(0); delay(80);
    float da = angle() - a0;
    if (fabsf(da) > 4) { pmax = p; break; }
  }
  float da = angle() - a0;
  motor(0);
  if (fabsf(da) < 4) { minv = old; Serial.println(F(">> Motor bewegt das Lenkrad nicht. Verkabelung, 5V an VCC, EEP-Bruecke pruefen.")); return; }
  minv = da < 0;
  Serial.printf(">> Motor %s (bewegt ab PWM %.0f, also PWM_MIN etwa %.0f)\n", minv ? "invertiert" : "normal", pmax, pmax * 0.7f);
  // zurück zur Mitte schieben
  for (int i = 0; i < 300; i++) { float x = angle() / MAX_DEG; motor(constrain(-x * 3.0f, -0.6f, 0.6f)); delay(5); }
  motor(0);
}

void cmdSpring() {
  if (!haveCenter) { Serial.println(F(">> Erst 'm' (Mitte)!")); return; }
  Serial.println(F(">> 5 s Rueckstellung: Lenkrad auslenken und loslassen. Drueckt es nach aussen: 't' wiederholen."));
  uint32_t t0 = millis(); float last = angle();
  while (millis() - t0 < 5000) {
    float a = angle(), v = (a - last) / 0.005f; last = a;
    float t = 0.5f * 3.0f * (-a / MAX_DEG) - 0.05f * v / 600.0f + 0.3f * constrain(v / 20.0f, -1.0f, 1.0f);
    if (fabsf(t) > 0.02f) t = (t > 0 ? 1 : -1) * (0.24f + fabsf(t) * 0.76f);
    motor(constrain(t, -1.0f, 1.0f)); delay(5);
  }
  motor(0); Serial.println(F(">> Ende Test"));
}

void cmdButtons() {
  Serial.println(F(">> Tastertest 10 s: A und B nacheinander druecken ..."));
  int nA = 0, nB = 0; bool oA = false, oB = false; uint32_t t0 = millis();
  while (millis() - t0 < 10000) {
    bool a = digitalRead(PIN_BTN1) == LOW, b = digitalRead(PIN_BTN2) == LOW;
    if (a && !oA) { nA++; Serial.printf("   Taster A gedrueckt (%d)\n", nA); }
    if (b && !oB) { nB++; Serial.printf("   Taster B gedrueckt (%d)\n", nB); }
    oA = a; oB = b; delay(20);
  }
  Serial.printf(">> Ende: A %d×, B %d×  ->  A %s, B %s\n", nA, nB, nA ? "OK" : "nichts erkannt (GPIO1/GND pruefen)", nB ? "OK" : "nichts erkannt (GPIO7/GND pruefen)");
}

void cmdSave() {
  prefs.putInt("cs", cs); prefs.putInt("ct", ct);
  prefs.putBool("sinv", sinv); prefs.putBool("tinv", tinv); prefs.putBool("minv", minv);
  prefs.putInt("tgf", tgf); prefs.putInt("tbf", tbf);
  Serial.print(F(">> Gespeichert: ")); summary();
  Serial.println(F("   Jetzt MiniLenkrad.ino aufspielen – sie uebernimmt diese Werte."));
}

void setup() {
  Serial.begin(115200);
  analogReadResolution(12);
  pinMode(PIN_BTN1, INPUT_PULLUP); pinMode(PIN_BTN2, INPUT_PULLUP);
  ledcAttach(PIN_IN1, 20000, 8); ledcAttach(PIN_IN2, 20000, 8); motor(0);
  prefs.begin("lenkrad", false);
  if (prefs.isKey("cs")) {
    cs = prefs.getInt("cs"); ct = prefs.getInt("ct"); haveCenter = true;
    sinv = prefs.getBool("sinv", false); tinv = prefs.getBool("tinv", false); minv = prefs.getBool("minv", false);
    tgf = prefs.getInt("tgf", 140); tbf = prefs.getInt("tbf", 140);
  }
  delay(1500);
  help(); Serial.print(F("Aktuell: ")); summary();
}

void loop() {
  static uint32_t tl = 0;
  if (Serial.available()) {
    char c = tolower(Serial.read());
    switch (c) {
      case 'm': cmdCenter(); break;
      case 'r': cmdRight(); break;
      case 'g': cmdTrig(true); break;
      case 'b': cmdTrig(false); break;
      case 't': cmdMotor(); break;
      case 'f': cmdSpring(); break;
      case 'k': cmdButtons(); break;
      case 's': cmdSave(); break;
      case 'l': live = !live; break;
      case 'x': prefs.clear(); haveCenter = false; Serial.println(F(">> Gespeicherte Werte geloescht")); break;
      case 'h': help(); summary(); break;
      default: break;            // Zeilenende usw. ignorieren
    }
  }
  if (live && millis() - tl > 250) {
    tl = millis();
    int rs = readAvg(PIN_STEER, 8), rt = readAvg(PIN_TRIG, 8);
    int d = (rt - ct) * (tinv ? -1 : 1);
    int gas = d > 0 ? constrain((int)(((float)d / max(1, tgf) - TRIG_DEAD) / (1 - TRIG_DEAD) * 100), 0, 100) : 0;
    int brk = d < 0 ? constrain((int)(((float)-d / max(1, tbf) - TRIG_DEAD) / (1 - TRIG_DEAD) * 100), 0, 100) : 0;
    float a = haveCenter ? angle() : 0;
    Serial.printf("Lenk-ADC %4d  Winkel %+6.1f°  |  Abzug-ADC %4d  Gas %3d%%  Bremse %3d%%  |  Taster A %s  B %s\n", rs, a, rt, gas, brk,
                  digitalRead(PIN_BTN1) == LOW ? "AN " : "aus", digitalRead(PIN_BTN2) == LOW ? "AN " : "aus");
  }
}
