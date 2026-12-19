# Mini-Lenkrad-Controller – Änderungen

Jeder Stand hat eine eigene Nummer. Die STL-Dateien tragen die Version, in der sich das Teil zuletzt geändert hat
(z. B. `griff_v3.5.stl`). Gleiche Nummer = gleiches Teil, nicht neu drucken.

## v3.22 (19.12.2026)
- Bodendeckel (Griff): unten 2 mm tiefe Vertiefung rund um das USB-Fenster (2 mm umlaufend, Radius 2 mm), damit das USB-C-Kabel ohne Akkupack wieder reinpasst.
- Neu drucken: **bodendeckel**

## v3.21 (19.12.2026)
- Akku-Bodenplatte: Tasche für den Steckerkörper (12,6 x 5,6 mm) durch die Platte mit Einführfase unten, damit der Ladestecker weiter rein geht.
- Neu drucken: **akku_bodenplatte**

## v3.20 (19.12.2026)
- Akku-Bodenplatte nur noch 1,2 mm statt 4 mm dick (Oberseite bleibt gleich), damit der USB-C-Ladestecker bis in die Buchse reicht.
  Die Schraubenköpfe stehen unten über (gewollt).
- Neu drucken: **akku_bodenplatte**

## v3.19 (19.12.2026)
- Akku-Klammer folgt jetzt der Griffkontur (gleiche Eckradien wie Griff/Knauf), 2,6 statt 2,2 mm Wand, gerundete Kanten.
  Durch die runden Ecken biegt sie sich beim Aufschieben nicht mehr nach außen auf. Flach drucken.
- Neu drucken: **akku_klammer**

## v3.18 (18.12.2026) – Tasterkappen für flachere Taster
- Für Taster 6 × 6 × 4,3 mm bzw. 6 × 6 × 4 mm (kürzerer Stößel): Tasterkappe mit Stößel innen (Ø 3,2, 0,7 bzw. 1,0 mm lang).
  Sonst unverändert; Halter, Tasterschuh und Getriebeplatte passen. Mit Kuppe nach unten drucken.
- Neu drucken: nur **tasterkappe_4.3mm** oder **tasterkappe_4.0mm** (2×)

## v3.17 (18.12.2026)
- Fünfte Schraube Kopfboden → Getriebeplatte vorne neben dem Abzug (x = −15, y = 25,5), mit eigenem Dom
  in der Getriebeplatte. Verhindert, dass sich der Kopfboden beim Gasgeben durch die Rückstellkraft durchbiegt.
  Der Dom sitzt vor dem Abzug-Poti an der Vorderwand; das Gewinde ist zu rund zwei Dritteln von Material umschlossen,
  die Kopfschalenwand stützt die offene Seite. Weiter nach hinten geht nicht, dort sitzt das Abzug-Poti. Einschubweg des Abzug-Potis bleibt frei.
  Schraube M3 × 16 von unten, frei erreichbar.
- Neu drucken: **kopfboden, getriebeplatte**

## v3.16 (17.12.2026) – Akku-Pack mit U-Klammer
- Keine federnden Teile mehr. Bodendeckel und Pack haben links und rechts je eine Nut (1,8 × 1,3 mm), hinten offen,
  vorne Anschlag. Pack per USB-C von unten einstecken, dann die U-Klammer (akku_klammer) von hinten aufschieben:
  ihre Rippen laufen oben in der Deckel-Nut und unten in der Pack-Nut und halten beides zusammen.
  Eine kleine Rastnoppe hält die Klammer in Endlage. Lösen: Klammer nach hinten abziehen.
- Pack oben mit geradem Band (4,5 mm) als Nutträger. Rest wie v3.15 (Zylinderkopf-Senkungen, LED-Löcher).
- Klammer stehend drucken (Rücken aufs Bett), ohne Stützen.
- Neu drucken: **bodendeckel**, akku_gehaeuse, akku_bodenplatte, akku_klammer (ersetzt v3.15)

## v3.15 (17.12.2026) – Akku-Pack mit Seitenklammern (verworfen)
- Keine Rastarme mehr im Griff (brachen ab). Stattdessen zwei seitliche Wippen-Klammern am Pack (10 mm breit,
  2,6 mm dick). Die Nase greift in eine Tasche im Bodendeckel. Abnehmen: beide Klammern unten zusammendrücken und
  nach unten abziehen.
- Bodendeckel 2,2 mm dicker (nach unten), Taschen für die Klammern, Senkungen Ø 6,6 × 3,1 für Zylinderkopf-
  schrauben M3 (keine Senkkopfschrauben nötig). Gleiche Senkungen in der Akku-Bodenplatte (4 mm dick).
- TP4056 jetzt mit der Bauteilseite nach vorne, zwei Löcher Ø 2 in der Vorderwand für die LEDs.
- Druck: Gehäuse stehend; unten an jeder Klammer ein kleiner Abbrech-Steg, nach dem Drucken abtrennen.
- Neu drucken: **bodendeckel**, akku_gehaeuse, akku_bodenplatte (ersetzt v3.14)

## v3.14 (17.12.2026) – Akku-Pack zum Einklipsen (verworfen, Rastarme zu schwach)
- Statt Manschette über den Knauf: Der Pack wird in den Bodendeckel eingeklipst.
  - Bodendeckel: zwei steife Rastarme mit Fenster ragen vorne und hinten in den Griff, zwei Schlitze für die Haken,
    USB-Fenster 11,8 × 4,8 mm. Bleibt wie bisher mit 2 × M3 am Griff verschraubt, ohne Pack normal nutzbar.
  - Akku-Gehäuse: zwei federnde Haken (14 mm lang, 1,8 mm dick, Nase 0,9 mm) gehen durch die Schlitze und rasten
    in die Fenster ein. Oben ein Ring als Gegenstück zum Griffknauf, Oberkante liegt plan am Bodendeckel.
  - Abnehmen: kräftig nach unten ziehen (Nasen oben und unten angeschrägt).
- Neu drucken: **bodendeckel**, akku_gehaeuse, akku_bodenplatte (ersetzt v3.13)

## v3.13 (17.12.2026) – Akku-Pack (verworfen, Manschette)
- Neu: Akku-Pack zum Aufstecken unten am Griff: akku_gehaeuse, akku_bodenplatte (2 × M3 × 8).
  Inhalt: LiPo 802036 (500 mAh), TP4056-Lademodul mit USB-C (Ladebuchse unten), USB-C-Stecker oben in die ESP-Buchse.
  Hält über den Stecker und 4 federnde Laschen, die über den Knauf des Griffs klicken.
- Bodendeckel v3.13: Fenster 11,8 × 4,8 mm statt 9,2 × 3,6 mm, damit der Steckerkörper bis an die ESP-Buchse reicht.
  Ohne Pack weiter normal nutzbar.
- Annahme Steckerkörper 11 × 4 mm: bitte nachmessen, dann passe ich Tasche und Fenster an.
- Neu drucken: **bodendeckel**, dazu die neuen Teile akku_gehaeuse, akku_bodenplatte

## v3.12 (17.12.2026) – Nachrüstteil
- Neu: tasterschuh_links / tasterschuh_rechts. Wird von unten auf die vorhandenen Tasterhalter der Getriebeplatte
  geschoben und angeklebt (0,15 mm Klebespalt). Schließt den Halter unten mit einem Boden, ein Stöpsel drückt den
  Taster von unten in Position, 1,4 mm Wand außen herum steift den Halter aus. Vorne bleibt Platz für Beine und Litzen.
- Passt an jede Getriebeplatte ab v3.0. Druckbar ohne Stützen (Boden aufs Bett).
- Nichts anderes neu drucken.

## v3.11 (17.12.2026) – nur Firmware
- MiniLenkrad: Taster A + B beim Einschalten gedrückt halten löscht alle gespeicherten Bluetooth-Kopplungen.
  Beim Start zeigt der serielle Monitor den Bluetooth-Namen und die Zahl der Kopplungen.
- Nichts neu drucken.

## v3.10 (17.12.2026) – nur Firmware
- MiniLenkrad: Rampe zur Mitte. Totzone 1,5° statt 4°; danach steigt über 4° eine Mindestkraft gleichmäßig an,
  sodass der Motor auch kleine Auslenkungen sicher zur Mitte zurückholt (v3.9 blieb zwischen ±16° stehen).
- Ausgang wird über 15 ms weich nachgeführt (Effekte wie Rubbeln/Stöße ungefiltert).
- In der Mitte (±1,5°, langsam) wird der Motor kurzgeschlossen: bremst sanft und hält das Rad auf 0.
- Hysterese 1,2 statt 1,6.
- Nichts neu drucken.

## v3.9 (17.12.2026) – nur Firmware
- MiniLenkrad gegen Zittern in der Mitte:
  - Reibungskompensation nur noch beim Lenken nach außen (vorher schob sie auch beim Zurücklaufen mit → Überschwingen).
  - Mindest-Dämpfung 0,6 im Bereich ±20° um die Mitte.
  - Hysterese am Motor: einschalten erst ab 1,6 × Kraft-Totzone, ausschalten bei 1 ×.
- Nichts neu drucken.

## v3.8 (17.12.2026) – nur Firmware
- MiniLenkrad: Totzone am Abzug 25 % für Gas und Bremse (vorher 12 ADC-Schritte). Danach geht es linear bis 100 %.
- Kalibrierung: neuer Befehl `k` = Tastertest (10 s, zählt A und B). Live-Anzeige zeigt die Taster, Gas/Bremse mit der gleichen Totzone.
- Nichts neu drucken.

## v3.7 (17.12.2026)
- Halteplatte Abzug-Poti (Kopfboden): 3 statt 2 mm dick, 3 mm näher am Abzug, unten beidseitig mit r 3 ausgerundet
  (war beim Festschrauben angebrochen).
- Abzug: Freigang Ø 7,8 für das Poti-Gewinde an der Nabe, weil das Poti jetzt näher sitzt. Die Welle steckt dadurch
  6,9 statt 5,5 mm in der Nabe.
- Neu drucken: **kopfboden, abzug**
- Firmware (MiniLenkrad + Kalibrierung): Lenk-Poti an GPIO3, Abzug-Poti an GPIO4 (vorher umgekehrt).

## v3.6 (17.12.2026)
- Getriebeplatte: Gewinde der vier unteren Dome beginnt direkt an der Dom-Unterkante (3 mm Ø 3,2, dann Ø 2,7).
  Vorher rutschte die Schraube über 10 mm frei hinein. Schrauben jetzt M3 × 16.
- Neu drucken: **getriebeplatte**

## v3.5 (17.12.2026)
- Griff wieder 35 × 35 mm; Ecken oben weich auf Radius 5 mm aufgefüllt, damit die Griffschrauben ganz im Material sitzen.
- Kernlöcher im Griff Ø 2,7 statt 2,5 (Griffschrauben und Bodendeckel).
- Zwei hintere Schrauben Kopfboden → Getriebeplatte von x = 18 auf 21,5 mm versetzt (vorher vom Griff verdeckt).
- Neu drucken: **griff, kopfboden, getriebeplatte** (Bodendeckel wie v3.0)

## v3.4 (16.12.2026) – verworfen
- Griff 37 × 37 mm. Zu massiv, passte nicht mehr zu Kopfboden und Bodendeckel. Durch v3.5 ersetzt.

## v3.3 (16.12.2026)
- Rückstellung Abzug: TPU-Block (TPU 85A, Varianten weich/mittel/hart) statt angedruckter Zickzack-Federn.
- Neu drucken: **kopfboden, tpu_block**

## v3.2 (16.12.2026)
- Abzug 1 cm näher am Griff.
- Neu drucken: **abzug**

## v3.1 (16.12.2026)
- Untere Schraubdome in der Getriebeplatte dicker (rissen beim Schrauben ab).
- Griff ergonomischer (Fingerstege, Handballen-Wölbung).
- Neu drucken: **getriebeplatte, griff**

## v3.0 (16.12.2026)
- Komplett gedruckter Stand mit 280er-Motor und den Daumentastern A (Schießen) und B (Ablegen) hinten am Kopf.
