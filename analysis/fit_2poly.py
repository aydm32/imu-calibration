import numpy as np
import pandas as pd
import glob

SENS_GYRO = 131.0
T0 = 25.0
FS = 100.0  # sample rate, Hz (set to your real value)
SETTLE_S = 10  # startup discard only

T_data, bias_data = [], []
files = sorted(glob.glob("data/thermal/*.csv"))
assert files, "no files found"

for f in files:
    df = pd.read_csv(f).iloc[int(SETTLE_S * FS) :]
    T = df.temp.values / 333.87 + 21.0
    g = df[["gx", "gy", "gz"]].values / SENS_GYRO
    T_data.append(T.mean())
    bias_data.append(g.mean(axis=0))
    print(
        f"{f}: T={T.mean():.2f} C (drift {T[-1]-T[0]:+.2f}), "
        f"bias={np.round(g.mean(axis=0), 3)}"
    )

T_data = np.array(T_data)
bias_data = np.array(bias_data)
x = T_data - T0
print(f"\n{len(x)} points, T range {T_data.min():.1f}..{T_data.max():.1f} C")

# Compare degrees per axis, highest power first
coeffs = {}
for deg in (1, 2):
    if len(x) < deg + 3:
        print(f"deg {deg}: not enough points, skipped")
        continue
    for i, ax in enumerate("xyz"):
        c = np.polyfit(x, bias_data[:, i], deg)
        res = bias_data[:, i] - np.polyval(c, x)
        print(f"deg {deg} g{ax}: residual RMS = {res.std():.4f} deg/s")
        coeffs[(deg, i)] = c

# Pick degree after inspecting the residuals above
DEG = 1
c_gx, c_gy, c_gz = (coeffs[(DEG, i)] for i in range(3))

np.savez(
    "data/bias_gyro/thermal_model.npz",
    T0=T0,
    deg=DEG,
    T_min=T_data.min(),
    T_max=T_data.max(),
    c_gx=c_gx,
    c_gy=c_gy,
    c_gz=c_gz,
)  # highest power first


# Applying it:
def gyro_bias(T, m):
    xT = np.clip(T, m["T_min"], m["T_max"]) - m["T0"]
    return np.array([np.polyval(m[k], xT) for k in ("c_gx", "c_gy", "c_gz")])
