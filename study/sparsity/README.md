# Sparsity study: can the detector skip zeros?

`measure.py` runs the integer model of the person detector on photos and counts which of the
accelerator's feed cycles are all zeros, for every kind of skipping an output-stationary array
could do, then gives the exact RUN_CYCLES of the zero skipping that was built (accel_engine
`ZSKIP`, MODE[5]) from the cycle model `dv/tb/zs_model.py`. The write-up is
`docs/learn/30-zero-skipping.md`.

```
python3 study/sparsity/measure.py --images <folder of .jpg> [--n 128] [--out results.json]
```

`results/coco128.txt` / `.json`: the 128 photos of the coco128 set (Ultralytics' first 128
COCO train2017 images, from github.com/ultralytics/assets releases), ground detector weights
(`ml/build/det_qparams.npz`). Summary: weights skip 0.1%; all-zero activation cycles 31.6% at
best; the built design 25.5% fewer accelerator cycles on average (21% to 40% per photo).
