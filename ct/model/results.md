# CT scanner: results (ct/model/evaluate.py)

The board's image is ct_model.Board's (the RTL matches it bit for bit, ct/dv/test_core.py).
Units: HU (water 0, air -1000), 1 pixel = 1 detector width = 1 mm, water mu 0.0192 / mm.

## 1. Accuracy (noiseless, 360 views over 180 degrees, Ram-Lak)

| phantom | board vs float FBP | board vs scikit-image | float FBP vs phantom |
|---|---|---|---|
| head | 0.77 | 4.11 | 37.6 |
| chest | 0.71 | 2.77 | 26.0 |
| bars | 0.78 | 1.43 | 11.6 |
| hip | 2.06 | 22.18 | 469.5 |

The board's fixed point (16-bit log, 25-bit FFTs, 18-bit filtered views, 8-bit interpolation, 27-bit sums) costs under 1 HU rms; filtered backprojection itself (edges, partial volume) costs far more against the phantom. scikit-image's iradon, an independent implementation, agrees to a few HU (its sinogram had to be resampled by half a detector: it centres the detectors at n/2).

## 2. Dose and noise (head, 360 views; brain ROIs)

| air photons a detector | Ram-Lak sd (HU) | Hann sd (HU) | Ram-Lak sd x sqrt(photons / 60000) |
|---|---|---|---|
| 1000 | 354.5 | 124.8 | 45.8 |
| 4000 | 165.9 | 61.5 | 42.8 |
| 15000 | 89.1 | 35.5 | 44.6 |
| 60000 | 44.4 | 16.4 | 44.4 |

Noise goes as 1 / sqrt(dose) (the last column stays put): a quarter of the dose doubles it. The Hann window cuts the noise about in half at the cost of sharpness (section 3).

## 3. Filters: resolution against noise (bars phantom, 360 views)

| window | rods 1.5 px | rods 2 px | rods 3 px | noise sd (HU) at 60000 |
|---|---|---|---|---|
| RAM-LAK | 0.32 | 0.50 | 0.91 | 62.6 |
| SHEPP-LOG | 0.25 | 0.44 | 0.84 | 50.2 |
| COSINE | 0.13 | 0.30 | 0.71 | 31.9 |
| HANN | 0.05 | 0.19 | 0.57 | 23.5 |

Rod contrast is peak minus gap over the rods' true 1000 HU. Ram-Lak keeps the most detail and the most noise; Shepp-Logan, cosine and Hann trade detail for less noise in that order.

## 4. Number of views (head, noiseless, Ram-Lak)

| views | rms error vs phantom (HU) |
|---|---|
| 30 | 150.5 |
| 60 | 62.1 |
| 120 | 40.6 |
| 240 | 37.7 |
| 360 | 37.6 |
| 720 | 37.5 |

From about 120 views on, the error is filtered backprojection's own (edges, partial volume); below that, streaks fan out from the skull's edges (the textbook full sampling, pi/2 x 256 ~ 400 views, matters for the finest detail, not for this phantom's smooth insides).

## 5. Air calibration (head, noiseless, detector gains spread 3 %)

| air scan | rms vs perfect detectors (HU) |
|---|---|
| the detectors' own (the board's L(air)) | 0.91 |
| none (one count for all) | 75.0 |

Each uncorrected detector adds the same error to every view, which backprojects into a ring about the centre at that detector's radius.

## 6. Metal (hip implants, steel +20000 HU)

| | soft tissue rms vs no metal (HU) |
|---|---|
| with the implants | 321 |

Behind the steel almost no photons arrive (a count of 0 is taken as 1: the log saturates), so those line integrals are wrong and noisy, and the filter spreads the error along their lines: dark and bright streaks between the implants. Real scanners fill those lines in before filtering (metal artefact reduction), which this design does not do.

