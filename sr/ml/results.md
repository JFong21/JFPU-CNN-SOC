| | Set5 | Set14 | BSD100 | Urban100 |
|---|---|---|---|---|
| bicubic | 33.64 / 0.9293 | 30.21 / 0.8682 | 29.55 / 0.8426 | 26.65 / 0.8406 |
| bicubic (hw) | 33.64 / 0.9293 | 30.21 / 0.8682 | 29.55 / 0.8426 | 26.65 / 0.8406 |
| float net c16 (h_c16s2.pt), no edge rule | 36.14 / 0.9528 | 32.19 / 0.9046 | 31.14 / 0.8859 | 28.80 / 0.8954 |
| float net c24 (h_c24s1.pt), no edge rule | 36.04 / 0.9535 | 32.20 / 0.9058 | 31.15 / 0.8872 | 28.93 / 0.8984 |
| int8 net (hw) | 36.30 / 0.9521 | 32.24 / 0.9041 | 31.18 / 0.8854 | 28.79 / 0.8948 |

PSNR dB / SSIM, luma, 2-pixel border cut. The int8 rows keep bicubic on the outer 2 LR pixels
(sr_model.EDGE); the float rows are from before that rule (no torch in the review container).

| int8 net vs bicubic | Set5 | Set14 | BSD100 | Urban100 |
|---|---|---|---|---|
| mean PSNR gain | +2.66 dB | +2.03 dB | +1.63 dB | +2.14 dB |
| pictures better | 5 / 5 | 14 / 14 | 100 / 100 | 100 / 100 |
| worst picture | +0.75 dB (img_004_SRF_2) | +0.55 dB (img_002_SRF_2) | +0.40 dB (img_096_SRF_2) | +0.63 dB (img_076_SRF_2) |

Board size: 320 x 240 centre crops, input 160 x 120 made by imresize

| | Set5 | Set14 | BSD100 | Urban100 |
|---|---|---|---|---|
| bicubic | 38.84 / 0.9654 (1) | 29.56 / 0.8637 (12) | 28.93 / 0.8349 (100) | 25.98 / 0.8143 (99) |
| int8 net (hw) | 40.18 / 0.9711 (1) | 31.77 / 0.9022 (12) | 30.62 / 0.8811 (100) | 28.13 / 0.8779 (99) |
