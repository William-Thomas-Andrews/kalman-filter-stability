# Kalman Filter Numerical Stability

Numerical stability study of Kalman filter 2d object tracking under varying
precision (float/double), measurement noise, and sub-algorithms:
standard vs. Joseph covariance update, Cholesky (Burden) vs. explicit inverse.

Incorporates a multithreaded producer-consumer measurement sensor and filter simulation.

## Build / run

```sh
./build.sh              # C++ release build  (debug | --clean | --test)
./run.sh                # run C++ executable (build/bin/kfstab)
```

## Layout

- `cpp/` – C++ core (`include/kf/`, `src/`, `apps/`, `tests/`)
- `results/` – inputs and outputs
