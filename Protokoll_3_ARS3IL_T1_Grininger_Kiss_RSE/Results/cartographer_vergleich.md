Referenz: Projektion nur mit /odom -> 2467 Zellen

| Konfiguration | Schärfe [Zellen] | max Δψ [°] | Zeit mit Δψ > 10° [s] | Drift Ende [cm / °] | belegte Zellen |
|---|---:|---:|---:|---:|---:|
| Default (turtlebot3_lds_2d.lua) | 6564 | 101 | 40.2 | 156.4 / 86.8 | 495 |
| V1: Submaps/Pose-Graph | 6201 | 92 | 40.2 | 133.7 / 75.2 | 511 |
| V2: Entzerrung, /scan roh | 6538 | 105 | 40.4 | 159.8 / 100.0 | 427 |
| V3: Entzerrung, /scan_fixed | 4820 | 35 | 4.4 | 3.7 / 2.9 | 533 |
| Tuned (V1 + V3) | 4823 | 34 | 4.6 | 3.0 / 3.1 | 641 |

-> /home/kisse/workspace/Semester_3_Unterricht/Protokoll_3_ARS3IL_T1_Grininger_Kiss_RSE/Images/cartographer_vergleich_gierwinkel.png
