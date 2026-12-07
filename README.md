# 🌨️ Lawn mower – Wheel slip

**Odometrie vs. Realität: Wie weit glaubt ein Mähroboter gefahren zu sein – und wie weit ist er wirklich gefahren?**

Aus einem einzigen Handyvideo (15 s, 60 fps) wird rekonstruiert, wo der Roboter laut Radodometrie sein müsste (**Soll**) und wo er tatsächlich ist (**Ist**). Es gibt keine weiteren Sensordaten: Radumdrehungen, Roboterpose, Kamerabewegung und Bodenkarte werden ausschließlich aus dem Video berechnet.

<p align="center">
  <img src="docs/demo.gif" width="720" alt="Annotiertes Video: AR-Overlay, Draufsicht und Strecke-Zeit-Diagramm">
  <br><sub>Annotiertes Video (2× Geschwindigkeit). Volle Auflösung mit Ton: <a href="results/Soll_Ist_Video.mp4"><b>results/Soll_Ist_Video.mp4</b></a></sub>
</p>

---

## 📊 Ergebnis

<p align="center">
  <img src="results/Soll_Ist_Odometrie.png" width="900" alt="Soll/Ist-Diagramm">
</p>

| Größe | Wert *(Einheit: Raddurchmesser)* |
|---|---:|
| Radumdrehungen (gemessen) | **8,2** |
| 🟠 Soll: Strecke laut Odometrie | **25,8** (geradeaus) |
| 🔵 Ist: Entfernung vom Start | **8,7** |
| Abweichung Soll ↔ Ist am Ende | **≈ 19,8** |
| Schlupf gesamt | **≈ 66 %** |
| Schlupf beim Fahren (ab t ≈ 7 s) | **≈ 40 %** |

> **Kurz gesagt:** Die Räder sind gut 8 Umdrehungen gefahren, aber nur etwa ein Drittel davon ist als Bewegung angekommen. Dazu kommt eine Drehung um ~45°, die die Odometrie gar nicht bemerkt.

---

## 🎬 Die drei Phasen

<p align="center">
  <img src="docs/phasen.jpg" width="900" alt="Standbilder der drei Phasen">
</p>

| Phase | Zeit | Was passiert | Odometrie |
|---|---|---|---|
| **1 · Durchdrehen** | 0 – 5,5 s | Räder drehen ~3,4× durch, Roboter steht | zählt ~11 Raddurchmesser „Fahrt“ |
| **2 · Fuß** | 5,5 – 7 s | Ein Fuß dreht den Roboter um ~45° nach links | bemerkt nichts (linkes = rechtes Rad → Kurs bleibt gerade) |
| **3 · Schlupf** | ab 7 s | Roboter fährt in neuer Richtung, aber nur ~60 % der Radstrecke kommen an | läuft geradeaus in die alte Richtung weiter |

<table>
<tr>
<td align="center" width="50%">
  <img src="docs/original_vs_overlay.gif" width="100%" alt="Original vs. Overlay"><br>
  <sub><b>Original ↔ Overlay</b> (Phase 1): Der Roboter (🔵) steht still, der Odometrie-„Geist“ (🟠) fährt schon davon.</sub>
</td>
<td align="center" width="50%">
  <img src="docs/ar_overlay.gif" width="62%" alt="AR-Overlay Phase 2 und 3"><br>
  <sub><b>Phase 2 → 3</b>: Fuß dreht den Roboter, danach fährt er mit Schlupf. Die blaue Bahn liegt genau auf den frischen Reifenspuren.</sub>
</td>
</tr>
</table>

---

## 🗺️ Draufsicht aus dem Video

<img align="right" src="docs/draufsicht.jpg" width="380" alt="Aus dem Video zusammengesetzte Draufsicht">

Alle Videobilder werden auf die Bodenebene entzerrt und zu einer Karte zusammengesetzt. Darauf sind eingezeichnet:

- 🔵 **Ist-Bahn** und Roboter (gemessen)
- 🟠 **Soll-Bahn** und Roboter laut Odometrie
- ⚪ **Kameraposition** und grauer **Kamerapfad**
- 🟡 **Sichtfeld der Kamera** im jeweiligen Moment

Die dunklen Flecken sind Bodenstellen, die im Video nie sichtbar waren, weil der Roboter darauf stand.

<br clear="right">

---

## 🔬 Methode

```mermaid
flowchart LR
    V[Handyvideo] --> T[Boden-Tracking<br/>LK + SIFT-Keyframes]
    V --> S[Speichen-Abtastung<br/>am Rad]
    T --> H[Bodenebene<br/>Homographie-Zerlegung]
    H --> K[Kamerapose<br/>je Frame]
    V --> R[STOP-Knopf<br/>Farbsegmentierung]
    K --> P[Roboterpose<br/>+ Parallaxe-Korrektur]
    R --> P
    S --> O[Radumdrehungen<br/>→ Odometrie]
    P --> IST[Ist-Bahn]
    O --> SOLL[Soll-Bahn]
    IST --> OUT[Diagramm · Karte · Video]
    SOLL --> OUT
```

### Radumdrehungen

<p align="center"><img src="docs/methode_rad.jpg" width="900" alt="Methode Raddrehung"></p>

Auf mehreren Ellipsen über der Felge wird das Helligkeitsprofil der Speichen abgetastet (a). Über die Zeit ergibt das ein Streifenmuster (c), aus dessen Frequenz die Speichen-Durchgangsrate folgt (≈ 6,4 Hz). Mit **11 Speichen** (b) entspricht das ≈ 0,58 Umdrehungen pro Sekunde. Linkes und rechtes Rad drehen gleich, deshalb ist die Odometrie-Bahn eine Gerade in Startrichtung mit der Länge *Umdrehungen × π*.

### Kamera-Tracking und Draufsicht

<p align="center"><img src="docs/methode_draufsicht.jpg" width="760" alt="Entzerrung auf die Bodenebene"></p>

- **Boden-Tracking:** Lucas-Kanade-Features auf dem Schnee (grüne Punkte im Video) liefern Frame für Frame eine Boden-Homographie. SIFT-Keyframes verhindern Drift.
- **Bodenebene:** Die Homographien werden mit einer angenommenen Handy-Brennweite (f ≈ 1170 px) zerlegt. Das ergibt die Ebenennormale und die Kameraposition je Frame.
- **Roboterpose:** Der rote STOP-Knopf wird per Farbe gefunden. Seine Lage gibt die Fahrtrichtung, seine Position (korrigiert um seine Höhe über dem Boden, also die Parallaxe) die Position.
- **Skalierung:** Der Raddurchmesser aus einer Seitenansicht im Video ist die Längeneinheit.

### Validierung

- Die rekonstruierte Ist-Bahn liegt im Video **genau auf den frischen Reifenspuren** im Schnee.
- Die projizierte 3D-Roboterbox sitzt über die gesamte Aufnahme auf dem Roboter, auch bei starken Kamerabewegungen.
- Die ganze Auswertung ist reproduzierbar (`run_all.sh`) und liefert bei jedem Lauf dieselben Zahlen.

### Annahmen und Unsicherheit (grob ±15 %)

- Brennweite der Handykamera ist angenommen, nicht kalibriert.
- Raddurchmesser und Robotergröße sind aus dem Bild geschätzt.
- In den letzten ~2 s (Roboter klein, Kamera schwenkt) wird die mittlere Raddrehzahl angenommen.
- Das erste Frame weicht in der Kameraeinstellung ab, daher sind die ersten 0,7 s auf die Startpose gesetzt.

---

## ▶️ Reproduzieren

```bash
pip install -r requirements.txt
./run_all.sh          # dauert ca. 6–8 Minuten
```

Benötigt `ffmpeg` im PATH und die Schrift DejaVu Sans. Zwischenergebnisse landen in `build/`, Endergebnisse in `results/`.

| Schritt | Skript | Aufgabe |
|---|---|---|
| 1 | `src/track.py` | Boden- und Roboter-Homographien (LK-Tracking) |
| 2 | `src/spin.py`, `src/spin2.py` | Speichenprofile → Radumdrehungen |
| 3 | `src/gsift.py`, `src/make_gr.py` | Boden-Registrierung mit SIFT-Keyframes |
| 4 | `src/topview.py` | Entzerrung auf die Bodenebene |
| 5 | `src/pose.py`, `src/fit_parallax.py` | Kamerapose, STOP-Knopf-Pose, Parallaxe-Faktor |
| 6 | `src/final.py` | Soll- und Ist-Trajektorie |
| 7 | `src/plot.py`, `src/mosaic.py`, `src/render.py` | Diagramm, Boden-Mosaik, annotiertes Video |

## 📁 Struktur

```
├── data/input.mp4              Originalvideo
├── results/
│   ├── Soll_Ist_Odometrie.png  Diagramm
│   ├── Soll_Ist_Video.mp4      annotiertes Video
│   └── standbilder/            Standbilder der Phasen
├── docs/                       Bilder und GIFs für diese README
├── src/                        Auswertung
└── run_all.sh                  komplette Pipeline
```
