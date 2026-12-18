# IMU Calibration (MPU6500)

Calibrating a cheap MEMS IMU from scratch, with real data, plain NumPy, and no black boxes.

A raw MPU6500 gives you numbers that are *almost* right. The gyroscope reads a few tenths of a degree per second while sitting still, the accelerometer does not read exactly 1 g on the axis that points up, and both drift with temperature. This repository measures these errors, models them, and removes them.

The goal is to understand the process well enough to reuse it in other projects (state estimation, UAV work, control).

## What this repo covers

| Step | Question | Method | Script |
| ------ | ---------- | -------- | -------- |
| 1 | How much does the gyro read when it is not moving? | Static mean over a long recording, with a drift check | `scripts/calibration.py` |
| 2 | What noise does the sensor have, and at what time scale? | Allan variance on a multi-hour static log | `scripts/alan_variance.py` |
| 3 | How wrong are the accelerometer scale, offset and axis alignment? | Six-position test, least-squares fit of a 3×3 matrix and a bias vector | `scripts/calibration.py` |
| 4 | How does the gyro bias change with temperature? | Bias vs. temperature, polynomial fit | `scripts/fit_2poly.py` |

## Hardware and units

- **Sensor:** InvenSense MPU6500 (3-axis gyroscope + 3-axis accelerometer).
- **Firmware:** `src/main.cpp`, built with PlatformIO (`platformio.ini`). It streams samples over serial.
- **Logging:** `scripts/serial_log.py` saves the stream to CSV in `data/`.

Raw readings are 16-bit integers. They are converted to physical units with the sensitivity of the configured full-scale range:

| Sensor | Full-scale range | Sensitivity |
|--------|------------------|-------------|
| Gyroscope | ±250 °/s | 131 LSB per °/s |
| Accelerometer | ±2 g | 16384 LSB per g |

> If you change the full-scale range in firmware, change the sensitivity in the scripts too. Everything downstream depends on it.

## Theory in short

### Error models

The sensor does not report the true value. For the gyroscope:

$$
\omega_\text{meas} = \omega + b_g + n_g
$$

where $b_g$ is a slowly changing bias and $n_g$ is noise. If the sensor is not moving, $\omega = 0$, so the average of the measurement estimates the bias directly.

For the accelerometer, a linear model captures scale error, axis misalignment and offset:

$$
y = K\,a + b_a + n_a
$$

where $a$ is the true specific force, $K$ is a 3×3 matrix (diagonal = scale factors, off-diagonal = cross-axis coupling) and $b_a$ is the offset. The calibrated reading is

$$
\hat a = K^{-1}\,(y - b_a)
$$

### Gyro bias

With $N$ static samples the bias estimate is the sample mean, and its uncertainty (assuming white noise) is the standard error:

$$
\hat b = \frac{1}{N}\sum_k \omega_k, \qquad \sigma_{\hat b} = \frac{\sigma_\omega}{\sqrt{N}}
$$

A **half-split check** compares the mean of the first half of the recording with the mean of the second half. If they differ by more than a few $\sigma_{\hat b}$, the sensor was still warming up or drifting, and the estimate should not be trusted.

Note that real gyro noise is not purely white, so $\sigma_{\hat b}$ is optimistic. The Allan variance below gives the honest picture.

### Allan variance

Allan variance describes how the averaged output of a static sensor behaves as the averaging time $\tau$ grows:

$$
\sigma^2(\tau) = \frac{1}{2(M-1)} \sum_{k=1}^{M-1} \left(\bar\omega_{k+1} - \bar\omega_k\right)^2
$$

where $\bar\omega_k$ are consecutive cluster averages of length $\tau$. On a log-log plot of $\sigma(\tau)$ the noise sources show up as straight-line segments:

| Noise source | Slope | How to read it |
| -------------- | ------- | ---------------- |
| Angle random walk (ARW) | −1/2 | value at $\tau = 1\,\text{s}$ |
| Bias instability | 0 (flat minimum) | minimum of the curve, divided by 0.664 |
| Rate random walk | +1/2 | value at $\tau = 3\,\text{s}$ on the +1/2 line |

The position of the minimum also tells you the best averaging time for a static bias estimate. Averaging longer than that stops helping.

### Six-position accelerometer calibration

Place the sensor still with each axis pointing up, then down:

| File | Ideal reading (g) |
| ------ | ------------------- |
| `ax+.csv` / `ax-.csv` | `[+1, 0, 0]` / `[−1, 0, 0]` |
| `ay+.csv` / `ay-.csv` | `[0, +1, 0]` / `[0, −1, 0]` |
| `az+.csv` / `az-.csv` | `[0, 0, +1]` / `[0, 0, −1]` |

An accelerometer at rest measures $+1\,g$ on the axis pointing **up** (it measures specific force, not gravity itself).

Stacking all samples as rows gives measured values $Y$ and ideal values $G$. A single least-squares problem then yields $K$ and $b_a$:

$$
[\,G \;\; \mathbf 1\,]\;X \approx Y, \qquad K = X_{1:3}^{\!\top}, \quad b_a = X_4
$$

After calibration, the mean of each position should match its ideal vector, and $|\hat a| \approx 1\,g$ in any orientation.

**Limits of this method:** it assumes the test fixture is perfectly orthogonal, so fixture errors end up inside $K$. It also needs a validation position that was *not* used in the fit (for example a 45° tilt), because the residuals on the fitting data are small by construction.

### Thermal drift

Gyro bias moves as the chip temperature changes. The `data/thermal/` recordings are used to fit bias as a function of temperature, and the model is stored in `data/bias_gyro/thermal_model.npz`.

## Repository layout

```
.
├── data/
│   ├── alan_variance/      # 1 h and 6 h static logs for Allan variance
│   ├── bias_gyro/          # 60 s / 120 s static logs, saved bias, thermal model
│   ├── sixpos/             # six orientations + calib_accel.npz
│   ├── thermal/            # logs recorded while the sensor warms up
│   └── *.csv               # other raw recordings
├── docs/
│   ├── figures/            # plots used in the write-ups
│   ├── imu/                # notes (IMU Calibration.md, MPU6050.md)
│   └── *.pdf               # datasheets and reference papers
├── scripts/
│   ├── serial_log.py       # record serial stream to CSV
│   ├── live_plot.py        # live view of the stream
│   ├── raw_to_phys.py      # raw counts -> °/s and g (*_phys.csv)
│   ├── calibration.py      # gyro bias + six-position accelerometer calibration
│   ├── alan_variance.py    # Allan deviation and noise parameters
│   ├── fit_2poly.py        # polynomial fit (thermal model)
│   └── cube.py             # 3D orientation visualisation
├── src/main.cpp            # firmware: read MPU6500, stream over serial
└── platformio.ini
```

## Data format

Raw CSV files (one header row) have these columns:

| Column | Content |
| -------- | --------- |
| 0 | timestamp (ms) |
| 1 | *(to be documented)* |
| 2–4 | accelerometer x, y, z (raw counts) |
| 5–7 | gyroscope x, y, z (raw counts) |

Files ending in `_phys.csv` contain the same data converted to °/s and g by `raw_to_phys.py`.

## Quick start

```bash
# 1. Python environment
python -m venv .venv && source .venv/bin/activate
pip install numpy matplotlib

# 2. Record data (sensor still, on a flat surface)
python scripts/serial_log.py

# 3. Run the calibration
python scripts/calibration.py
```

`calibration.py` prints the gyro bias with its uncertainty and the half-split check, then runs the six-position fit and prints the residual of each position. It saves:

- `data/bias_gyro/bias_gyro.npy`: gyro bias, in °/s
- `data/sixpos/calib_accel.npz`: accelerometer `K`, `b_acc` and its inverse

### Recording tips

- Let the sensor warm up for a few minutes before recording. Bias drifts most right after power-on.
- Keep it perfectly still. Even table vibration shows up in the data.
- Drop the first samples after each flip in the six-position test (the scripts skip the first 200).
- Note the temperature and the sensor's full-scale settings with every dataset.

## Applying the calibration

```python
import numpy as np

SENS_GYRO, SENS_ACCEL = 131.0, 16384.0

bias = np.load("data/bias_gyro/bias_gyro.npy")          # °/s
cal = np.load("data/sixpos/calib_accel.npz")
K, b_acc = cal["K"], cal["b_acc"]

def calibrate(raw_accel, raw_gyro):
    a = raw_accel / SENS_ACCEL                           # g
    w = raw_gyro / SENS_GYRO                             # °/s
    a_cal = np.linalg.solve(K, (a - b_acc).T).T          # K^-1 (a - b)
    w_cal = w - bias
    return a_cal, w_cal
```

## Results

Figures are in `docs/figures/`.

![Gyro Allan deviation](docs/figures/avar_gyro_timeseries.png)

| Quantity | Value |
| ---------- | ------- |
| Gyro bias (x, y, z) | *fill in from `calibration.py`* |
| Angle random walk | *fill in from `alan_variance.py`* |
| Bias instability | *fill in from `alan_variance.py`* |
| Accelerometer `K` diagonal | *fill in* |
| Accelerometer `b_acc` | *fill in* |

## Roadmap

- [ ] Independent validation of the accelerometer calibration (tilted position)
- [ ] Temperature compensation applied inside the pipeline
- [ ] Magnetometer-free orientation estimate (complementary filter / EKF) using the calibrated data
- [ ] Turn the notes in `docs/` into a Quarto blog series

## References

- InvenSense, *MPU-6500 Register Map and Descriptions* (`docs/MPU6500_RegisterMap.pdf`)
- STMicroelectronics, *Parameters and calibration of a low-g 3-axis accelerometer* (`docs/dm00119044-...pdf`)
- N. El-Sheimy, H. Hou, X. Niu, "Analysis and Modeling of Inertial Sensors Using Allan Variance," *IEEE Transactions on Instrumentation and Measurement*, 57(1), 2008
- IEEE Std 952-1997, *Specification Format Guide and Test Procedure for Single-Axis Interferometric Fiber Optic Gyros* (the standard Allan-variance noise terms)

## License

See [LICENSE](LICENSE).

# IMU Calibration (MPU6500)

Calibrating a cheap MEMS IMU from scratch, with real data, plain NumPy, and no black boxes.

A raw MPU6500 gives you numbers that are *almost* right. The gyroscope reads a few tenths of a degree per second while sitting still, the accelerometer does not read exactly 1 g on the axis that points up, and both drift with temperature. This repository measures these errors, models them, and removes them.

The goal is to understand the process well enough to reuse it in other projects (state estimation, UAV work, control).

## What this repo covers

| Step | Question | Method | Script |
| ------ | ---------- | -------- | -------- |
| 1 | How much does the gyro read when it is not moving? | Static mean over a long recording, with a drift check | `scripts/calibration.py` |
| 2 | What noise does the sensor have, and at what time scale? | Allan variance on a multi-hour static log | `scripts/alan_variance.py` |
| 3 | How wrong are the accelerometer scale, offset and axis alignment? | Six-position test, least-squares fit of a 3×3 matrix and a bias vector | `scripts/calibration.py` |
| 4 | How does the gyro bias change with temperature? | Bias vs. temperature, polynomial fit | `scripts/fit_2poly.py` |

## Hardware and units

- **Sensor:** InvenSense MPU6500 (3-axis gyroscope + 3-axis accelerometer).
- **Firmware:** `src/main.cpp`, built with PlatformIO (`platformio.ini`). It streams samples over serial.
- **Logging:** `scripts/serial_log.py` saves the stream to CSV in `data/`.

Raw readings are 16-bit integers. They are converted to physical units with the sensitivity of the configured full-scale range:

| Sensor | Full-scale range | Sensitivity |
|--------|------------------|-------------|
| Gyroscope | ±250 °/s | 131 LSB per °/s |
| Accelerometer | ±2 g | 16384 LSB per g |

> If you change the full-scale range in firmware, change the sensitivity in the scripts too. Everything downstream depends on it.

## Theory in short

### Error models

The sensor does not report the true value. For the gyroscope:

$$
\omega_\text{meas} = \omega + b_g + n_g
$$

where $b_g$ is a slowly changing bias and $n_g$ is noise. If the sensor is not moving, $\omega = 0$, so the average of the measurement estimates the bias directly.

For the accelerometer, a linear model captures scale error, axis misalignment and offset:

$$
y = K\,a + b_a + n_a
$$

where $a$ is the true specific force, $K$ is a 3×3 matrix (diagonal = scale factors, off-diagonal = cross-axis coupling) and $b_a$ is the offset. The calibrated reading is

$$
\hat a = K^{-1}\,(y - b_a)
$$

### Gyro bias

With $N$ static samples the bias estimate is the sample mean, and its uncertainty (assuming white noise) is the standard error:

$$
\hat b = \frac{1}{N}\sum_k \omega_k, \qquad \sigma_{\hat b} = \frac{\sigma_\omega}{\sqrt{N}}
$$

A **half-split check** compares the mean of the first half of the recording with the mean of the second half. If they differ by more than a few $\sigma_{\hat b}$, the sensor was still warming up or drifting, and the estimate should not be trusted.

Note that real gyro noise is not purely white, so $\sigma_{\hat b}$ is optimistic. The Allan variance below gives the honest picture.

### Allan variance

Allan variance describes how the averaged output of a static sensor behaves as the averaging time $\tau$ grows:

$$
\sigma^2(\tau) = \frac{1}{2(M-1)} \sum_{k=1}^{M-1} \left(\bar\omega_{k+1} - \bar\omega_k\right)^2
$$

where $\bar\omega_k$ are consecutive cluster averages of length $\tau$. On a log-log plot of $\sigma(\tau)$ the noise sources show up as straight-line segments:

| Noise source | Slope | How to read it |
| -------------- | ------- | ---------------- |
| Angle random walk (ARW) | −1/2 | value at $\tau = 1\,\text{s}$ |
| Bias instability | 0 (flat minimum) | minimum of the curve, divided by 0.664 |
| Rate random walk | +1/2 | value at $\tau = 3\,\text{s}$ on the +1/2 line |

The position of the minimum also tells you the best averaging time for a static bias estimate. Averaging longer than that stops helping.

### Six-position accelerometer calibration

Place the sensor still with each axis pointing up, then down:

| File | Ideal reading (g) |
| ------ | ------------------- |
| `ax+.csv` / `ax-.csv` | `[+1, 0, 0]` / `[−1, 0, 0]` |
| `ay+.csv` / `ay-.csv` | `[0, +1, 0]` / `[0, −1, 0]` |
| `az+.csv` / `az-.csv` | `[0, 0, +1]` / `[0, 0, −1]` |

An accelerometer at rest measures $+1\,g$ on the axis pointing **up** (it measures specific force, not gravity itself).

Stacking all samples as rows gives measured values $Y$ and ideal values $G$. A single least-squares problem then yields $K$ and $b_a$:

$$
[\,G \;\; \mathbf 1\,]\;X \approx Y, \qquad K = X_{1:3}^{\!\top}, \quad b_a = X_4
$$

After calibration, the mean of each position should match its ideal vector, and $|\hat a| \approx 1\,g$ in any orientation.

**Limits of this method:** it assumes the test fixture is perfectly orthogonal, so fixture errors end up inside $K$. It also needs a validation position that was *not* used in the fit (for example a 45° tilt), because the residuals on the fitting data are small by construction.

### Thermal drift

Gyro bias moves as the chip temperature changes. The `data/thermal/` recordings are used to fit bias as a function of temperature, and the model is stored in `data/bias_gyro/thermal_model.npz`.

## Repository layout

```
.
├── data/
│   ├── alan_variance/      # 1 h and 6 h static logs for Allan variance
│   ├── bias_gyro/          # 60 s / 120 s static logs, saved bias, thermal model
│   ├── sixpos/             # six orientations + calib_accel.npz
│   ├── thermal/            # logs recorded while the sensor warms up
│   └── *.csv               # other raw recordings
├── docs/
│   ├── figures/            # plots used in the write-ups
│   ├── imu/                # notes (IMU Calibration.md, MPU6050.md)
│   └── *.pdf               # datasheets and reference papers
├── scripts/
│   ├── serial_log.py       # record serial stream to CSV
│   ├── live_plot.py        # live view of the stream
│   ├── raw_to_phys.py      # raw counts -> °/s and g (*_phys.csv)
│   ├── calibration.py      # gyro bias + six-position accelerometer calibration
│   ├── alan_variance.py    # Allan deviation and noise parameters
│   ├── fit_2poly.py        # polynomial fit (thermal model)
│   └── cube.py             # 3D orientation visualisation
├── src/main.cpp            # firmware: read MPU6500, stream over serial
└── platformio.ini
```

## Data format

Raw CSV files (one header row) have these columns:

| Column | Content |
| -------- | --------- |
| 0 | timestamp (ms) |
| 1 | *(to be documented)* |
| 2–4 | accelerometer x, y, z (raw counts) |
| 5–7 | gyroscope x, y, z (raw counts) |

Files ending in `_phys.csv` contain the same data converted to °/s and g by `raw_to_phys.py`.

## Quick start

```bash
# 1. Python environment
python -m venv .venv && source .venv/bin/activate
pip install numpy matplotlib

# 2. Record data (sensor still, on a flat surface)
python scripts/serial_log.py

# 3. Run the calibration
python scripts/calibration.py
```

`calibration.py` prints the gyro bias with its uncertainty and the half-split check, then runs the six-position fit and prints the residual of each position. It saves:

- `data/bias_gyro/bias_gyro.npy`: gyro bias, in °/s
- `data/sixpos/calib_accel.npz`: accelerometer `K`, `b_acc` and its inverse

### Recording tips

- Let the sensor warm up for a few minutes before recording. Bias drifts most right after power-on.
- Keep it perfectly still. Even table vibration shows up in the data.
- Drop the first samples after each flip in the six-position test (the scripts skip the first 200).
- Note the temperature and the sensor's full-scale settings with every dataset.

## Applying the calibration

```python
import numpy as np

SENS_GYRO, SENS_ACCEL = 131.0, 16384.0

bias = np.load("data/bias_gyro/bias_gyro.npy")          # °/s
cal = np.load("data/sixpos/calib_accel.npz")
K, b_acc = cal["K"], cal["b_acc"]

def calibrate(raw_accel, raw_gyro):
    a = raw_accel / SENS_ACCEL                           # g
    w = raw_gyro / SENS_GYRO                             # °/s
    a_cal = np.linalg.solve(K, (a - b_acc).T).T          # K^-1 (a - b)
    w_cal = w - bias
    return a_cal, w_cal
```

## Results

Figures are in `docs/figures/`.

![Gyro Allan deviation](docs/figures/avar_gyro_timeseries.png)

| Quantity | Value |
| ---------- | ------- |
| Gyro bias (x, y, z) | *fill in from `calibration.py`* |
| Angle random walk | *fill in from `alan_variance.py`* |
| Bias instability | *fill in from `alan_variance.py`* |
| Accelerometer `K` diagonal | *fill in* |
| Accelerometer `b_acc` | *fill in* |

## Roadmap

- [ ] Independent validation of the accelerometer calibration (tilted position)
- [ ] Temperature compensation applied inside the pipeline
- [ ] Magnetometer-free orientation estimate (complementary filter / EKF) using the calibrated data
- [ ] Turn the notes in `docs/` into a Quarto blog series

## References

- InvenSense, *MPU-6500 Register Map and Descriptions* (`docs/MPU6500_RegisterMap.pdf`)
- STMicroelectronics, *Parameters and calibration of a low-g 3-axis accelerometer* (`docs/dm00119044-...pdf`)
- N. El-Sheimy, H. Hou, X. Niu, "Analysis and Modeling of Inertial Sensors Using Allan Variance," *IEEE Transactions on Instrumentation and Measurement*, 57(1), 2008
- IEEE Std 952-1997, *Specification Format Guide and Test Procedure for Single-Axis Interferometric Fiber Optic Gyros* (the standard Allan-variance noise terms)

## License

See [LICENSE](LICENSE).
