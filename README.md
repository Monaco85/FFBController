# FFBController – Mini-Lenkrad mit Force Feedback

Ein Handcontroller in Pistolengriff-Form wie bei einer RC-Fernsteuerung: oben ein kleines Lenkrad mit echtem
Motor-Force-Feedback, vorne ein Abzug für Gas und Bremse, hinten zwei Daumentaster. Gebaut für das Browser-Rennspiel
[ObstacleRacer](https://github.com/flo199213/ObstacleRacer). Unter Windows und Android funktioniert er auch als
normaler Bluetooth-Gamecontroller.

![Controller mit Akku-Pack](docs/bilder/controller.png)

**Aktueller Stand: v3.18.** Jede Änderung steht in der [CHANGELOG.md](CHANGELOG.md).
Eine bebilderte Schritt-für-Schritt-Bauanleitung gibt es hier:
[Bauanleitung (Folien)](https://claude.ai/artifact/SsWC4k4svk97A6t3nozcHb).

## Funktionen

- **Lenkrad** oben, für Links- und Rechtshänder. Lenkwinkel über ein Poti, Rückstellung und Effekte über einen 280er-Motor mit
  Getriebe 1:12.
- **Force Feedback** im Spiel: Rückstellkraft, Dämpfung, Rubbeln und Stöße. Ohne Spiel hält eine leichte eigene
  Rückstellung das Rad in der Mitte.
- **Abzug** für Gas (ziehen) und Bremse (drücken). Er federt über einen eingelegten TPU-Block in die Mitte zurück,
  die ersten 25 % des Wegs sind Totzone.
- **Daumentaster A und B** hinten am Kopf. Im Spiel ist A „Schießen“ und B „Ablegen“.
- **Bluetooth LE** über einen ESP32-C3 Super Mini. Er meldet sich gleichzeitig als HID-Gamepad
  (X = Lenkung, Y = Gas, Rz = Bremse, Tasten 1 und 2) und mit dem Lenkrad-Protokoll von ObstacleRacer, das
  Force Feedback kann.
- **Optionaler Akku-Pack** zum Anstecken unten am Griff: LiPo 500 mAh, Laden über USB-C, zwei LEDs zeigen den Ladestand.

## Inhalt des Repositorys

| Ordner | Inhalt |
|---|---|
| [`stl/`](stl) | Alle Druckteile. Die Nummer im Dateinamen ist die Version, in der sich das Teil zuletzt geändert hat. |
| [`firmware/MiniLenkrad`](firmware/MiniLenkrad) | Firmware für den normalen Betrieb |
| [`firmware/Kalibrierung`](firmware/Kalibrierung) | Kalibrier- und Test-Firmware (serieller Monitor) |
| [`cad/`](cad) | Parametrisches Modell in Python (manifold3d), aus dem alle STLs erzeugt werden |
| [`docs/bilder`](docs/bilder) | Bilder, Schaltplan |
| [`CHANGELOG.md`](CHANGELOG.md) | Versionsgeschichte: was sich wann geändert hat und was neu gedruckt werden muss |

## Druckteile

![Druckteile](docs/bilder/teile.png)

| Teil | Material | Hinweis |
|---|---|---|
| kopfschale, kopfboden, getriebeplatte, griff, bodendeckel | PLA | ohne Stützen |
| lenkrad, lenksaeule, zwischenrad, ritzel, lagerring | PLA (Zahnräder gern PETG) | |
| abzug, schlitten, tasterkappe (2×) | PLA | Tasterkappen v3.18 für flache Taster mit der Kuppe nach unten drucken |
| tpu_block_weich / _mittel / _hart | **TPU 85A**, 100 % Füllung | eine Variante, „mittel“ zum Anfangen |
| tasterschuh_links / _rechts | PLA | Nachrüstteil, wird auf die Tasterhalter geklebt |
| akku_gehaeuse, akku_bodenplatte, akku_klammer | PLA | nur für den Akku-Pack; die Klammer mit dem Rücken aufs Bett |

Tasterkappen gibt es in drei Ausführungen:

- `tasterkappe_2x_v3.0` für Taster 6 × 6 × 5 mm
- `tasterkappe_4.3mm_2x_v3.18` für Taster 6 × 6 × 4,3 mm
- `tasterkappe_4.0mm_2x_v3.18` für Taster 6 × 6 × 4,0 mm

Drucker beim Entwickeln: Bambu Lab P1S. Alle Teile sind so konstruiert, dass sie ohne Stützen druckbar sind.

## Material

**Elektronik**
- ESP32-C3 Super Mini
- DRV8833-Motortreiber (Modul)
- 280er-Gleichstrommotor (3–6 V), Ø 24 mm, Welle Ø 2 mm
- 2× Poti WH148 B10K, 6-mm-Rändelwelle (Lenkung und Abzug)
- 2× Taster 6 × 6 mm (5 mm oder 4,3 mm hoch, passende Kappe wählen)
- Elko 470 µF, Litze
- Optional Akku-Pack: LiPo 802036 (3,7 V, 500 mAh), TP4056-Lademodul mit USB-C und Schutzschaltung,
  USB-C-Stecker zum Löten

**Schrauben** (alle M3 mit Zylinderkopf, die Köpfe sitzen versenkt)
- 9× M3 × 16: 4 Griff-Kopfboden, 5 Kopfboden-Getriebeplatte
- 6× M3 × 8: 4 Säulen, 2 Bodendeckel; dazu 2× M3 × 8 für die Akku-Bodenplatte
- 2× M2,5 × 6 für den Motor
- Achse Zwischenrad M3 × 25 mit Mutter und Scheibe, Lenkrad M3 × 12

**Sonstiges:** 2 Stück Filament 1,75 mm (je 4 mm) als Dübel, Heißkleber, Klebepad, etwas Fett.

## Schaltplan

![Schaltplan](docs/bilder/schaltplan.png)

| ESP32-C3 | Anschluss |
|---|---|
| GPIO 3 | Lenk-Poti, Schleifer (Mitte) |
| GPIO 4 | Abzug-Poti, Schleifer (Mitte) |
| GPIO 6 / GPIO 5 | DRV8833 IN1 / IN2 |
| GPIO 1 | Taster A → GND |
| GPIO 7 | Taster B → GND |
| 3V3 / GND | Potis außen, DRV8833 EEP (Brücke!) |
| 5V / GND | DRV8833 VCC / GND, Elko 470 µF |

- Die Taster brauchen keine Widerstände, die Firmware schaltet die internen Pull-ups ein. Am 6×6-Taster
  zwei **diagonal** gegenüberliegende Beine nehmen.
- Ohne Verbindung von **EEP/nSLEEP** am DRV8833 nach 3V3 bleibt der Treiber im Schlafmodus und der Motor still.
- **Akku-Pack:** Akku an B+/B− des TP4056, OUT+ an VBUS des USB-C-Steckers, OUT− an GND. Der Stecker steckt
  beim Anstecken in die USB-Buchse des ESP.
- **Ladestrom:** Das TP4056-Modul lädt ab Werk mit 1 A. Für den 500-mAh-Akku den Widerstand am PROG-Pin
  (meist 1,2 kΩ) gegen **2,4 kΩ** tauschen, dann lädt es mit etwa 0,5 A.

## Firmware

Entwicklung mit der Arduino-IDE:
- Board „ESP32C3 Dev Module“, **USB CDC On Boot: Enabled**
- Arduino-ESP32-Core 3.x oder neuer (getestet 4.0.0)
- Bibliothek **NimBLE-Arduino** von h2zero, Version 2.x (getestet 2.6.0)

### 1. Kalibrieren

`firmware/Kalibrierung/Kalibrierung.ino` aufspielen, den seriellen Monitor mit 115200 Baud öffnen
(Zeilenende „Neue Zeile“) und die Befehle der Reihe nach eingeben:

| Befehl | Bedeutung |
|---|---|
| `m` | Mitte speichern (Lenkrad gerade, Abzug los) |
| `r` | Lenkrichtung lernen (ganz nach rechts drehen und halten) |
| `g` / `b` | Gas- bzw. Bremsweg lernen (Abzug ganz ziehen bzw. drücken) |
| `t` | Motortest: erkennt die Motorrichtung und den Anlaufwert |
| `f` | Rückstellung 5 s testen |
| `k` | Tastertest (10 s, zählt A und B) |
| `s` | alles speichern |

### 2. Normalbetrieb

Danach `firmware/MiniLenkrad/MiniLenkrad.ino` aufspielen. Sie liest die gespeicherten Werte.

- **Bluetooth-Name:** `OR-Lenkrad-XXXX`
- **Windows:** Einstellungen → Bluetooth → Gerät hinzufügen. Danach erscheint er unter `joy.cpl` als Gamecontroller.
- **Kopplungen löschen:** Taster A und B beim Einschalten gedrückt halten, dann das Gerät in Windows entfernen und neu koppeln.
- **ObstacleRacer:** Das Spiel verbindet sich über Web Bluetooth mit dem Lenkrad-Protokoll (Dienst
  `4f520001-1e1d-4c3a-9d6b-4c656e6b7261`). Die Beschreibung des Protokolls steht im README von ObstacleRacer.

Wichtige Einstellungen oben im Sketch:

| Einstellung | Bedeutung |
|---|---|
| `TRIG_DEAD` | Totzone am Abzug, 25 % |
| `CENTER_DEAD` | Totzone der Rückstellung in der Mitte, 1,5° |
| `RAMP_DEG` / `RAMP_T` | Rampe der Rückstellkraft zur Mitte: weich, ohne Zittern |
| `CENTER_DAMP` | Dämpfung um die Mitte gegen Überschwingen |
| `PWM_MIN` | Anlaufwert des Motors (zeigt der Motortest `t`) |

## Zusammenbau in Kürze

Ausführlich und mit Bildern steht alles in der [Bauanleitung](https://claude.ai/artifact/SsWC4k4svk97A6t3nozcHb).

1. **Kopf:** Zwischenrad und Lenksäule in die Kopfschale, Tasterkappen von innen einsetzen.
2. **Getriebeplatte:**
   - Lenk-Poti und Lagerring einsetzen.
   - Taster von unten einschieben und optional den Tasterschuh aufkleben.
   - Motor mit 2 × M2,5 anschrauben, Ritzel aufstecken.
   - Platte mit 4 × M3 × 8 in den Kopf schrauben, die Zwischenrad-Achse von oben einschrauben.
3. **Unterteil:**
   - Abzug von unten in den Kopfboden stecken, den TPU-Block von oben einlegen.
   - Abzug-Poti von der Seite einsetzen.
   - Griff von oben mit 4 × M3 × 16 anschrauben.
   - Elektronik-Schlitten von unten einschieben, Bodendeckel mit 2 × M3 × 8 anschrauben.
4. **Zusammensetzen:** Kabel anlöten. Das Unterteil mit 5 × M3 × 16 von unten an den Kopf schrauben, die fünfte
   Schraube sitzt vorne neben dem Abzug. Zum Schluss das Lenkrad aufsetzen.
5. **Akku-Pack (optional):**
   - Akku und Lademodul ins Gehäuse setzen, Stecker einkleben, Bodenplatte anschrauben.
   - Pack unten einstecken und die U-Klammer von hinten aufschieben.

![Akku-Pack](docs/bilder/akkupack.png)

## CAD

Das Modell ist vollständig in Python geschrieben (`cad/`). Benötigt werden `manifold3d`, `trimesh` und `numpy`.

| Datei | Inhalt |
|---|---|
| `controller3.py` | Hauptmodell (Kopf, Getriebe, Griff, Abzug, Taster) |
| `akku3.py` | Akku-Pack, Bodendeckel mit Nuten, U-Klammer |
| `tasterschuh.py` | Nachrüstteil für die Tasterhalter |
| `export_v3.py` | erzeugt die STLs nach `stl_v3/` |
| `check3.py`, `montage3.py` | Kollisions- und Montageprüfung: Lässt sich jedes Teil kollisionsfrei einsetzen? |
| `render_v3.py` + `rast.c` | einfacher Software-Renderer für die Bilder: `gcc -O3 -o rast rast.c -lm` |

```bash
pip install manifold3d trimesh numpy pillow
cd cad
python3 export_v3.py
python3 montage3.py
```

Konstruktionsregeln, die im Modell umgesetzt sind:

- **Schraublöcher:** Die ersten 3 mm haben Ø 3,2, danach folgt das Kernloch Ø 2,7. So lassen sich M3-Schrauben
  direkt in PLA eindrehen.
- **Schrauben:** Keine Senkkopfschrauben. Zylinderköpfe sitzen in Senkungen Ø 6,6 × 3,1 mm.
- **Drucken:** Keine Stützen, Überhänge höchstens 45°, kurze Brücken.

## Offene Punkte

- Maß des USB-C-Steckers im Akku-Pack ist geschätzt (Körper 11 × 4 mm), bitte nachmessen
- Achse Zwischenrad und Lenkrad noch mit Senkkopfschrauben, Umstellung auf Zylinderkopf geplant
- Lenkung im Spiel: Expo-Kurve wie bei RC-Fernsteuerungen für feineres Geradeausfahren
