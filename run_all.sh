#!/usr/bin/env bash
# Komplette Auswertung: Video -> Tracking -> Trajektorien -> Diagramm + annotiertes Video
set -euo pipefail
cd "$(dirname "$0")"
mkdir -p build
cp data/input.mp4 build/v.mp4
cd src
python3 track.py ../build/v.mp4     # Boden- und Roboter-Homographien (LK-Tracking)
python3 spin.py                     # Speichen-Profile am Rad
python3 spin2.py                    # Speichenfrequenz -> Radumdrehungen
python3 gsift.py                    # Boden-Registrierung mit SIFT-Keyframes (weniger Drift)
python3 make_gr.py                  # Homographien auf Referenzframe
python3 topview.py                  # Draufsicht-Rektifizierung (Kamera-Intrinsik angenommen)
python3 pose.py                     # Kamerapositionen + STOP-Knopf-Pose
python3 fit_parallax.py             # Kontrolle: Parallaxe-Faktor
python3 final.py                    # Soll-/Ist-Trajektorien
python3 plot.py                     # Diagramm
python3 mosaic.py                   # Boden-Mosaik
python3 render.py                   # Annotiertes Video + Standbilder
cd ..
mkdir -p results/standbilder
cp build/Soll_Ist_Odometrie.png build/Soll_Ist_Video.mp4 results/
cp build/still_*.png results/standbilder/
