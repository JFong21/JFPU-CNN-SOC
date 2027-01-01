# Robot mapper: how well it maps

`make -C slam eval` (model/evaluate.py): the bit-exact model, so exactly what the board computes,
on whole tours of the simulated office floor (model/sl_world.py), against the true poses and walls.
Position error: metres from the true pose at every scan; heading error: degrees. Map: cells with
L > 20 are walls; precision = walls within a cell of a real wall, recall = real walls the robot saw
that have a wall cell within a cell.

| drive | scans | mode | position rms | position max | heading max | odometry alone: rms / max | map precision | map recall |
|---|---|---|---|---|---|---|---|---|
|  seed 1 | 2137 | SLAM | 0.056 m | 0.109 m | 1.08 | 4.47 m / 9.62 m | 72.7 % | 85.0 % |
|  seed 2 | 2137 | SLAM | 0.037 m | 0.065 m | 0.69 | 3.81 m / 8.39 m | 85.3 % | 96.6 % |
|  seed 3 | 2137 | SLAM | 0.052 m | 0.080 m | 0.85 | 4.15 m / 9.11 m | 76.1 % | 92.1 % |
|  seed 1 | 2137 | odometry only | 4.472 m | 9.621 m | 58.02 | 4.47 m / 9.62 m | 11.7 % | 24.3 % |
| harder odometry, seed 1 | 2137 | SLAM | 0.065 m | 0.107 m | 2.36 | 12.13 m / 24.39 m | 67.6 % | 80.3 % |
| harder odometry, seed 1 | 2137 | odometry only | 12.131 m | 24.393 m | 179.93 | 12.13 m / 24.39 m | 10.5 % | 22.4 % |

results.png: the maps of seed 1 (SLAM, odometry only), then the harder drive (SLAM, odometry only);
green the board's path, orange the odometry's.
