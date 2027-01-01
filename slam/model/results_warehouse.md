# Robot mapper in a warehouse

`make -C slam eval-wh` (model/evaluate_warehouse.py): the bit-exact model, so exactly what the board
computes, on whole tours (3000 scans, 5 minutes) of the simulated warehouse (model/sl_warehouse.py):
22 m x 16 m, four rows of 12 m shelves, a 540-beam lidar that sees 10 m, odometry whose turns come out
3 % wrong. People walk loops around the shelves at 1.0-1.4 m/s and step aside to pass the robot.
Map precision and recall as in results.md (people aren't in the truth, so their marks count against
precision).

| seed | people | position rms | position max | heading max | lost (> 0.5 m) | odometry alone: rms / max | map precision | map recall |
|---|---|---|---|---|---|---|---|---|
| 1 | 0 | 0.075 m | 0.131 m | 1.00 | never | 6.77 m / 12.77 m | 78.1 % | 91.7 % |
| 2 | 0 | 0.066 m | 0.173 m | 0.93 | never | 6.98 m / 13.52 m | 80.2 % | 91.8 % |
| 3 | 0 | 0.122 m | 0.187 m | 1.32 | never | 7.02 m / 13.25 m | 60.5 % | 78.3 % |
| 4 | 0 | 0.064 m | 0.133 m | 0.95 | never | 6.04 m / 10.59 m | 78.6 % | 92.4 % |
| 5 | 0 | 0.101 m | 0.325 m | 1.24 | never | 6.92 m / 12.89 m | 72.1 % | 86.4 % |
| 1 | 3 | 0.136 m | 0.243 m | 1.65 | never | 6.74 m / 12.64 m | 53.2 % | 71.1 % |
| 2 | 3 | 0.087 m | 0.139 m | 1.09 | never | 7.37 m / 13.53 m | 70.8 % | 85.7 % |
| 3 | 3 | 0.103 m | 0.180 m | 1.41 | never | 6.97 m / 13.18 m | 61.5 % | 81.8 % |
| 4 | 3 | 0.085 m | 0.174 m | 1.08 | never | 6.19 m / 10.86 m | 76.6 % | 87.5 % |
| 5 | 3 | 0.081 m | 0.205 m | 1.13 | never | 7.03 m / 13.04 m | 71.3 % | 85.0 % |
| 1 | 5 | 0.067 m | 0.174 m | 0.94 | never | 6.84 m / 12.84 m | 77.7 % | 92.6 % |
| 2 | 5 | 0.082 m | 0.216 m | 0.92 | never | 7.39 m / 13.54 m | 69.7 % | 88.9 % |
| 3 | 5 | 0.124 m | 0.185 m | 1.47 | never | 7.10 m / 13.44 m | 60.9 % | 77.4 % |
| 4 | 5 | 0.043 m | 0.072 m | 0.72 | never | 6.39 m / 11.15 m | 78.3 % | 99.8 % |
| 5 | 5 | 0.101 m | 0.174 m | 1.17 | never | 7.05 m / 13.13 m | 68.0 % | 84.3 % |

results_warehouse.png: seed 1 with nobody about, then with five people; green the board's path,
orange the odometry's.
