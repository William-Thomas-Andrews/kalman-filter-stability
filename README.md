# Kalman Filter Numerical Stability (Satellite Tracking)

Study numerical stability of Kalman filter satellite tracking under varying
precision (float/double), measurement noise, and sub-algorithms:
standard vs. Joseph covariance update, Cholesky (Burden) vs. explicit inverse.

## Build / run

```sh
./build.sh              # C++ release build  (debug | --clean | --test | --python)
./build.sh --python     # also set up .venv with python deps
./run.sh                # run C++ executable (build/bin/kfstab)
./run.sh py run_ratio_sweep.py
```

## Layout

- `cpp/` – C++ core (`include/kf/`, `src/`, `apps/`, `tests/`)
- `python/kfstab/` – Python implementation / analysis
- `python/scripts/` – experiment entry points
- `configs/` – experiment configs
- `data/`, `results/` – inputs and outputs
