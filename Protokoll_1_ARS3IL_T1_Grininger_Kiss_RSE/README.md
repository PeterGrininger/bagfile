# ARS3IL Übung 1: Odometrie und Laserscanner (TurtleBot3, ROS 2 Jazzy)

| Ordner | Inhalt |
|---|---|
| `Messaufnahmen/` | aufgenommene Bags (Tabelle unten) |
| `Scripts/` | Auswerteskripte (lesen die Bags direkt, ohne `ros2 bag play`) |
| `Scripts/excercise_1/` | ROS-2-Paket mit den Nodes und Launch-Dateien (eigene README) |
| `Results/` | CSV-Ergebnisse, `Auswertung_Laserscanner_4_5.md` |
| `Images/` | Plots, RViz-Screenshots, Fotos des Testfelds |
| `Exercise_1.pdf`, `Exercise_1_Zusatz.pdf` | Angabe |

Alle Befehle werden im Ordner `bagfile` ausgeführt. Bags können nur mit Namen angegeben
werden (`subset_5minSTILL` statt `Messaufnahmen/subset_5minSTILL`).

## Ergebnisse reproduzieren

Die Schritte der Reihe nach ausführen. In Klammern steht, wo das Ergebnis im Protokoll vorkommt.

**0. Umgebung (in jeder neuen Shell)**

```bash
cd <pfad>/bagfile
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install      # nur beim ersten Mal bzw. nach Änderungen am Paket
source install/setup.bash
```

**1. Odometrie aus den Encoder-Ticks (Abb. 4)**: Näherung, exakte Gleichung und `/odom`, Fahrt vom 19.11.
Das Plot-Fenster schließen, dann ist das Skript fertig.

```bash
python3 Scripts/odometry_calculations.py
```
→ `Results/odometrie_trajektorien.csv`, `Images/odometrie_vergleich_plot.png`

**2. Eigene Odometrie als ROS-Node mit RViz (Abb. 2, 3, Tab. 4)**: Quadratfahrt vom 12.11.
Läuft in Echtzeit (ca. 70 s), danach mit `Ctrl+C` beenden.

```bash
ros2 launch excercise_1 odometry_replay.launch.py \
    bag:=Messaufnahmen/rosbag2_2026_11_12-11_10_48 output_file:=Results/trajectories_11_10_48.csv
python3 Scripts/plot_trajectories.py Results/trajectories_11_10_48.csv
```
→ `Images/trajectories_11_10_48_plot.png`, `Results/trajectories_11_10_48_points.csv` (Punkte-Tabelle)

**3. Kennwerte des Laserscanners (Tab. 5)**

```bash
python3 Scripts/messwert_aufloesung.py subset_5minSTILL
```
→ Ausgabe auf der Konsole

**4. Statistik je Messrichtung und Histogramm der Distanzsummen (Abb. 7, 9, Tab. 6)**

```bash
python3 Scripts/analyze_scan_bag.py subset_5minSTILL
python3 Scripts/analyze_scan_bag.py subset_5min_90d
python3 Scripts/plot_scan_statistics.py Results/5minSTILL_scan_statistics.csv
python3 Scripts/plot_scan_histogram.py  Results/5minSTILL_scan_sums.csv
python3 Scripts/plot_scan_histogram.py  Results/5min_90d_scan_sums.csv
```
→ `Results/{5minSTILL,5min_90d}_scan_{statistics,sums}.csv`,
`Images/5minSTILL_scan_statistics_plot.png`, `Images/5minSTILL_scan_sums_histogram.png`

**5. Scan über dem Foto des Testfelds (Abb. 6, 8)**

```bash
python3 Scripts/plot_scan_overlay.py subset_5minSTILL subset_5min_90d
```
→ `Images/scan_xy_foto.png`, `Images/scan_xy_foto_sigma.png`

**6. Vergleich mit dem Datenblatt des LDS-01 (Abb. 10, Tab. 7)**

```bash
python3 Scripts/datenblatt_vergleich.py
```
→ Tabelle auf der Konsole, `Images/datenblatt_vergleich.png`

**7. Zusatz: Orientierungskorrektur mit Winkelhistogramm (Abb. 11)**: braucht die CSVs aus Schritt 4

```bash
python3 Scripts/angle_histogram.py --estimate 90
```
→ `Images/vergleich_5min_winkelhistogramm.png`

Die Schritte 1 und 3 bis 7 liefern bei gleichen Bags dieselben Dateien. Schritt 2 spielt die
Bag live ab, deshalb weichen in der Trajektorien-CSV einzelne Zeitstempel ab. Die Werte der
Punkte-Tabelle bleiben gleich. Die RViz-Bilder (Abb. 2, 5) sind Screenshots. Die
Laser-Bags lassen sich so in RViz ansehen:
`ros2 launch excercise_1 laser_replay.launch.py bags:=Messaufnahmen/subset_5minSTILL analyze:=false`

## Bags (`Messaufnahmen/`)

| Bag | Dauer | Inhalt |
|---|---|---|
| `rosbag2_2026_11_12-09_56_59`, `…11_04_08`, `…11_10_48` | 70 / 76 / 66 s | Quadrat + Diagonale per Teleop |
| `rosbag2_2026_11_12-10_55_22`, `…10_56_01` | je 34 s | Roboter steht, Test der Laser-Nodes |
| `rosbag2_2026_11_19-12_28_12` | 123 s | freie Fahrt, gültiges `/odom` |
| `subset_5minSTILL` | 310 s | nur `/scan`, Roboter steht im Testfeld |
| `subset_5min_90d` | 65 s | nur `/scan`, Roboter um ca. 90° gedreht |

In den Bags vom 12.11. ist `/odom` defekt (x ≈ −6,7·10^248 m). Die Launch-Dateien blenden
deshalb das TF aus der Bag über `tf_filter` aus (Details in `Scripts/excercise_1/README.md`).

## Nodes und Skripte

ROS-2-Paket `excercise_1` (Nodes, Start über die Launch-Dateien `odometry_replay.launch.py` und
`laser_replay.launch.py`). Die Rechenfunktionen liegen ohne ROS-Abhängigkeit in `odometry_core.py`
und `laser_core.py`, Nodes und Skripte rechnen dadurch gleich.

| Node / Skript | Aufgabe | Ein- / Ausgabe | Schritt |
|---|---|---|---|
| `my_odometry` (Node) | Odometrie aus den Encoder-Ticks, mit und ohne IMU-Orientierung | `/sensor_state`, `/imu` → `/my_odom`, `/my_odom_imu` | 2 |
| `trajectory_logger` (Node) | schreibt alle Odometrie-Varianten in eine CSV-Datei | `/odom`, `/my_odom`, `/my_odom_imu` → CSV | 2 |
| `tf_filter` (Node) | entfernt die defekte Transformation odom → base_footprint aus dem Bag | `/tf_bag` → `/tf` | 2 |
| `scan_statistics` (Node) | Mittelwert, Varianz und Standardabweichung je Messrichtung | `/scan` → CSV | – |
| `scan_sum` (Node) | Summe aller Distanzen je Scan | `/scan` → CSV | – |
| `odometry_calculations.py` | Näherung und exakte Gleichung offline, Vergleich mit `/odom` | Bag → CSV, Plot | 1 |
| `plot_trajectories.py` | Plot der Trajektorien, signifikante Punkte | CSV → Plot, CSV | 2 |
| `messwert_aufloesung.py` | Messwerte je Scan, Auflösung, Field of View | Bag → Konsole | 3 |
| `analyze_scan_bag.py` | Statistik und Summen direkt aus dem Bag (wie die Nodes) | Bag → CSV | 4 |
| `plot_scan_statistics.py`, `plot_scan_histogram.py` | Plots der Statistik und Histogramm der Summen | CSV → Plots | 4 |
| `plot_scan_overlay.py` | mittlerer Scan über dem Foto des Testfelds | Bag → Plots | 5 |
| `datenblatt_vergleich.py` | Vergleich mit dem Datenblatt des LDS-01 | Bag → Plot, Konsole | 6 |
| `angle_histogram.py` | Zusatz: Orientierungskorrektur mit Winkelhistogramm | CSV → Plot | 7 |
| `compare_scan_bags.py` | Vergleich der beiden Stillstands-Bags (Ausrichtung, σ, Intensität) | Bag → Plots | – |
| `scan_statistik.py`, `scan_summen_histogramm.py` | ältere Variante von Schritt 4 mit interaktivem Plot-Fenster | Bag → CSV, Plot | – |
| `datenfluss.dot` | Datenfluss-Diagramm (`dot -Tpng -Gdpi=150 Scripts/datenfluss.dot -o Images/datenfluss.png`) | → PNG | – |

Die Laser-Nodes laufen während der Wiedergabe mit
`ros2 launch excercise_1 laser_replay.launch.py bags:="…"` (→ `Results/scan_statistics.csv`, `scan_sums.csv`).
