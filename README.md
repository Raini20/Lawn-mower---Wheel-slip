# Odometrie vs. Realität – Schlupfanalyse eines Mähroboters im Schnee

Aus einem einzigen Handyvideo (15 s, 60 fps) wird rekonstruiert,
**wo der Roboter laut Radodometrie sein müsste (Soll)** und **wo er tatsächlich ist (Ist)**.
Es gibt keine weiteren Sensordaten – alles wird aus dem Video berechnet.

![Soll/Ist-Diagramm](results/Soll_Ist_Odometrie.png)

## Ergebnis

| Größe | Wert (Einheit: Raddurchmesser) |
|---|---|
| Radumdrehungen (gemessen) | 8,2 |
| Soll – Strecke laut Odometrie | 25,8 (geradeaus) |
| Ist – Entfernung vom Start | 8,7 |
| Abweichung Soll ↔ Ist am Ende | ≈ 19,8 |
| Schlupf gesamt | ≈ 66 % |
| Schlupf beim Fahren (ab t ≈ 7 s) | ≈ 40 % |

Ablauf im Video:

1. **0 – 5,5 s:** Räder drehen durch, der Roboter steht. Die Odometrie zählt trotzdem ~11 Raddurchmesser.
2. **5,5 – 7 s:** Ein Fuß dreht den Roboter um ~45° nach links. Die Odometrie bemerkt das nicht
   (linkes und rechtes Rad drehen gleich → Soll-Kurs bleibt geradeaus).
3. **ab 7 s:** Der Roboter fährt in der neuen Richtung, aber mit starkem Schlupf.

Annotiertes Video: [`results/Soll_Ist_Video.mp4`](results/Soll_Ist_Video.mp4) –
AR-Overlay im Originalbild (Bodenraster, Kamera-Tracking-Punkte, Ist-Roboter + Bahn, Soll-„Geist“),
daneben eine aus dem Video zusammengesetzte Draufsicht mit Kameraposition/-sichtfeld und das Strecke-Zeit-Diagramm.
Standbilder liegen in [`results/standbilder/`](results/standbilder/).

## Methode

| Schritt | Skript | Was passiert |
|---|---|---|
| 1 | `track.py` | Lucas-Kanade-Tracking: Boden-Homographie und Roboter-Homographie Frame für Frame |
| 2 | `spin.py`, `spin2.py` | Speichenmuster auf einer Ellipse am Rad abtasten → Speichen-Durchgangsfrequenz (≈ 6,4 Hz) → Radumdrehungen (11 Speichen) |
| 3 | `gsift.py`, `make_gr.py` | Boden-Registrierung mit SIFT-Keyframes gegen Drift, Bezug auf Referenzframe |
| 4 | `topview.py` | Bodenebene aus Homographie-Zerlegung (angenommene Handy-Brennweite f ≈ 1170 px) → metrische Draufsicht |
| 5 | `pose.py`, `fit_parallax.py` | Kameraposition je Frame; Roboterpose über den roten STOP-Knopf (Farbsegmentierung), Parallaxe-Korrektur über manuell markierte Radaufstandspunkte |
| 6 | `final.py` | Ist-Trajektorie + Soll-Trajektorie (Odometrie: Gerade in Startrichtung, Länge = Umdrehungen · π) |
| 7 | `plot.py`, `mosaic.py`, `render.py` | Diagramm, Boden-Mosaik, annotiertes Video |

**Einheit:** 1 = Raddurchmesser (eine Radumdrehung = π). Die Skalierung kommt aus dem Raddurchmesser
in einer Seitenansicht des Videos.

**Validierung:** Die rekonstruierte Ist-Bahn deckt sich im Video mit den frischen Reifenspuren im Schnee,
und die projizierte Roboter-Box sitzt über die gesamte Aufnahme auf dem Roboter.

**Annahmen / Unsicherheit (grob ±15 %):** Brennweite der Handykamera, Raddurchmesser aus dem Bild geschätzt,
in den letzten ~2 s (Roboter klein, Kamera schwenkt) wird die mittlere Raddrehzahl angenommen,
das erste Frame weicht in der Kameraeinstellung ab (erste 0,7 s auf Startpose gesetzt).

## Reproduzieren

```bash
pip install -r requirements.txt
./run_all.sh          # dauert ca. 6–8 Minuten
```

Zwischenergebnisse landen in `build/`, die Endergebnisse in `results/`.
Benötigt `ffmpeg` im PATH und die Schrift DejaVu Sans.
