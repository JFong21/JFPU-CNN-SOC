# Robot mapper: how well it maps

`make -C slam eval` (model/evaluate.py): the bit-exact model, so exactly what the board computes,
on whole tours of the simulated office floor (model/sl_world.py), against the true poses and walls.
Position error: metres from the true pose at every scan; heading error: degrees. Map: cells with
L > 20 are walls; precision = walls within a cell of a real wall, recall = real walls the robot saw
that have a wall cell within a cell.

| drive | scans | mode | position rms | position max | heading max | odometry alone: rms / max | map precision | map recall |
|---|---|---|---|---|---|---|---|---|
|  seed 1 | 2137 | SLAM | 0.055 m | 0.092 m | 1.19 | 4.47 m / 9.62 m | 81.6 % | 90.5 % |
|  seed 2 | 2137 | SLAM | 0.061 m | 0.101 m | 3.06 | 3.81 m / 8.39 m | 82.5 % | 93.6 % |
|  seed 3 | 2137 | SLAM | 0.082 m | 0.142 m | 2.41 | 4.15 m / 9.11 m | 65.3 % | 83.5 % |
|  seed 1 | 2137 | odometry only | 4.472 m | 9.621 m | 58.02 | 4.47 m / 9.62 m | 9.7 % | 29.2 % |
| harder odometry, seed 1 | 2137 | SLAM | 0.062 m | 0.099 m | 3.42 | 12.13 m / 24.39 m | 83.2 % | 95.0 % |
| harder odometry, seed 1 | 2137 | odometry only | 12.131 m | 24.393 m | 179.93 | 12.13 m / 24.39 m | 7.2 % | 28.6 % |

results.png: the maps of seed 1 (SLAM, odometry only), then the harder drive (SLAM, odometry only);
green the board's path, orange the odometry's.
