import numpy as np

# ---------- Phase A: gyro bias ----------
#  choose the data file for 1 min
data = np.genfromtxt("data/mpu_t5.csv", delimiter=",", skip_header=1)

SENS_GYRO = 131.0
SENS_ACCEL = 16384.0

g = data[:, 5:8] / SENS_GYRO  # (N, 3)  °/s
a = data[:, 2:5] / SENS_ACCEL  # (N, 3)  g
N = len(g)

print(f"N = {N}   duration = {(data[-1,0] - data[0,0])/1000:.1f} s\n")

bias_gyro = g.mean(axis=0)
std_gyro = g.std(axis=0, ddof=1)
sem_gyro = std_gyro / np.sqrt(N)

print("Gyro bias (per axis):")
for name, b, s, e in zip("xyz", bias_gyro, std_gyro, sem_gyro):
    print(f"  b_{name} = {b:+.4f} °/s   std = {s:.4f}   σ_b̂ = {e:.5f}")

# Half-split gate
half = N // 2
print("\nHalf-split verification:")
ok = True
for name, i in zip("xyz", range(3)):
    b1 = g[:half, i].mean()
    b2 = g[half:, i].mean()
    d = b2 - b1
    passed = abs(d) < 4 * sem_gyro[i]
    ok &= passed
    print(
        f"  {name}: half1={b1:+.4f}  half2={b2:+.4f}  Δ={d:+.5f}   "
        f"{'✓' if passed else '✗ FAIL'}"
    )

# Accel flat check
am = a.mean(axis=0)
nrm = np.linalg.norm(am)
print(f"\nAccel flat check:")
print(f"  mean = [{am[0]:+.4f}, {am[1]:+.4f}, {am[2]:+.4f}] g")
print(f"  |a|  = {nrm:.4f}   (want ≈ 1.00 ± 0.03)")

if not ok:
    np.save("data/bias_gyro/bias_gyro.npy", bias_gyro)
    print("\n⚠ Half-split FAILED — do not trust these bias values.")
else:
    np.save("data/bias_gyro/bias_gyro.npy", bias_gyro)
    print(f"\nsaved bias_gyro.npy = {bias_gyro}")

# ---------- Phase B: six-position accel ----------
# Ideal gravity vectors (units of g). Adjust signs if your labels differ:
#   ax+  = X axis points UP          → ideal [+1, 0, 0]
#   ax-  = X axis points DOWN         → ideal [-1, 0, 0]
#   (same pattern for y, z)
positions = [
    ("ax+", np.array([+1.0, 0.0, 0.0])),
    ("ax-", np.array([-1.0, 0.0, 0.0])),
    ("ay+", np.array([0.0, +1.0, 0.0])),
    ("ay-", np.array([0.0, -1.0, 0.0])),
    ("az+", np.array([0.0, 0.0, +1.0])),
    ("az-", np.array([0.0, 0.0, -1.0])),
]

SKIP = 200  # drop transient samples after each flip

Y_list, G_list = [], []
for name, ideal in positions:
    arr = np.genfromtxt(f"data/sixpos/{name}.csv", delimiter=",", skip_header=1)
    a_meas = arr[SKIP:, 2:5] / SENS_ACCEL  # (N, 3)
    Y_list.append(a_meas)
    G_list.append(np.tile(ideal, (len(a_meas), 1)))

Y = np.vstack(Y_list)  # (N_total, 3)  measured
G = np.vstack(G_list)  # (N_total, 3)  ideal

# Homogeneous least squares
A_aug = np.hstack([G, np.ones((len(G), 1))])  # (N, 4)
B_aug = np.hstack([Y, np.ones((len(Y), 1))])  # (N, 4)

X, *_ = np.linalg.lstsq(A_aug, B_aug, rcond=None)
X = X.T  # (4, 4)

K = X[:3, :3]
b_acc = X[:3, 3]
K_inv = np.linalg.inv(X)

print("\nAccel K (scale & cross-axis):")
print(K)
print(f"\nAccel bias (g): {b_acc}")


# Verify residuals
def correct(arr):
    h = np.hstack([arr, np.ones((len(arr), 1))])
    return (K_inv @ h.T).T[:, :3]


print("\nResiduals after correction (want |a| ≈ 1.000 ± 0.01):")
for name, ideal in positions:
    arr = np.genfromtxt(f"data/sixpos/{name}.csv", delimiter=",", skip_header=1)
    a_meas = arr[SKIP:, 2:5] / SENS_ACCEL
    a_corr = correct(a_meas)
    m = a_corr.mean(axis=0)
    print(
        f"  {name}: mean=[{m[0]:+.4f},{m[1]:+.4f},{m[2]:+.4f}]  "
        f"|a|={np.linalg.norm(m):.4f}  err={m - ideal}"
    )

np.savez("data/sixpos/calib_accel.npz", K=K, b_acc=b_acc, K_inv=K_inv)
print("\nsaved calib_accel.npz")
