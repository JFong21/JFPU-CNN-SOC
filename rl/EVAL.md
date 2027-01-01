# How well does the chip learn?

`make compare` (model/compare.py). Every player plays the same integer paddle game
(model/rl_game.py) and is scored the same way: greedy play (no exploration) on four evaluation
games it never trained on (game seeds 0x5EED, 0xBEEF, 0xCAFE, 0xF00D), 5,000 decisions each.
The score is the hit rate: balls returned / balls that reached the paddle line.

- **chip**: model/rl_model.py `Agent(fixed=True)`, which the RTL matches bit for bit
  (rl/dv/test_core.py checks every decision, every curve point and all 643 weights).
- **float64**: the same learner with the same first weights, the same random streams and the
  same game, but every multiply, sum and update in float64 with no rounding or saturation.
- **random**, **follow the ball** (move toward the ball's x), **predict the landing** (compute
  where the ball will cross the paddle line, bounces included, and go there): hand-written.

Each seed gives the learner its own first weights, exploration, replay sampling and training game.
400,000 decisions is about 8 seconds of the chip at 50 MHz. A seed "learned" if its final greedy
hit rate is at least 90%.

| player | hit rate (greedy, 4 eval games) |
|---|---:|
| random (every step) | 11.5% |
| follow the ball (every step) | 73.5% |
| follow the ball (every 4 steps) | 41.5% |
| predict the landing (every step) | 99.8% |
| predict the landing (every 4 steps) | 99.8% |

The learner decides every 4 game steps (action repeat), so "every 4 steps" is the fair hand-written
comparison: following the ball then drops to 41.5%, while the network has learned to move to where
the ball will land.

| seed | chip (fixed point) | float64 | chip first >= 90% at | float first >= 90% at |
|---:|---:|---:|---:|---:|
| 1 | 98.5% | 99.0% | 175,000 | 100,000 |
| 2 | 92.8% | **80.1%** | 150,000 | 275,000 |
| 3 | 98.3% | 95.5% | 175,000 | 375,000 |
| 4 | 97.0% | 98.3% | 150,000 | 100,000 |
| 5 | 94.3% | 98.0% | 175,000 | 125,000 |
| 6 | 97.2% | 97.4% | 100,000 | 175,000 |
| 7 | **84.4%** | 96.6% | never | 125,000 |
| 8 | 97.3% | 95.0% | 75,000 | 100,000 |
| 9 | 98.3% | 97.6% | 300,000 | 250,000 |
| 10 | 97.4% | 96.8% | 175,000 | 125,000 |
| 11 | 97.6% | **84.7%** | 200,000 | 250,000 |
| 12 | 93.6% | 91.3% | 250,000 | 250,000 |

| | mean | median | learned (>= 90%) | failed seeds |
|---|---:|---:|---:|---|
| chip (fixed point) | 95.6% | 97.2% | 11 of 12 | 7 (84.4%) |
| float64 | 94.2% | 96.7% | 10 of 12 | 2 (80.1%), 11 (84.7%) |

![learning curves](../docs/learn/img/92-curves.png)

## What this says, and what it doesn't

- The fixed-point learner is as good as float64 here: the means are within noise of each other and
  each fails on different seeds. The 24-bit master weights (updates down to 2^-20) and the rounding
  everywhere are enough; nothing in the fixed-point version is tuned beyond the float one.
- Every learner beats following the ball (73.5%) by a wide margin, and all 24 runs end above it;
  none reaches the hand-written predictor (99.8%) on average.
- The curves are noisy. Deep Q-learning is known for this: a greedy policy can drop 20-40 points
  between two checkpoints and come back (see seed 7 at 325k-375k). The on-board curve shows the
  same thing, because it is the same arithmetic.
- The final scores flatter both learners a little. Over every checkpoint from 200k to 400k (9 per
  seed, 108 per learner) the chip averages 89.3% (median 95.1%) and float64 89.9% (median 95.0%),
  and 74% of checkpoints are at or above 90% for both. The on-board exam (one game, 1,024
  decisions) swings the same way: seed 1's exams average about 82% between 350k and 400k while
  its greedy score at 400k is 98.5%. Judge a seed by its curve, not one point.
- A seed's score is one snapshot at 400k, and the curves swing. Float seeds 2 and 11 had passed
  90% earlier (seed 2 was at 97.2% at 350k, seed 11 at 95.0% at 375k) and dipped at the last
  exam; chip seed 7 never reached 90% and swung between 60% and 84% over its last 125k. The
  comparison stops at a fixed budget on purpose; with a longer run they may pass, or others may dip.
- Twelve seeds is a small sample: a 1-in-12 against a 2-in-12 failure rate is not a real
  difference between fixed point and float.
- Method choices made on the float model before the fixed-point one existed (see the guide):
  one-sample updates never learned reliably; minibatch 32 with replay, a target network and
  action repeat 4 did. These were picked on seeds 1-8; seeds 9-12 were run only for this table.

Raw numbers and curves: model/results.json. Plot: `python3 model/plot.py model/results.json out.png`.
