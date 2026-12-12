import time
import numpy as np
import serial
import pyqtgraph as pg
from pyqtgraph.Qt import QtCore

PORT = "/dev/ttyUSB0"
BAUD = 115200
WINDOW = 1000  # samples (10 s at 100 Hz)
SENS_GYRO = 131.0
SENS_ACCEL = 16384.0
FS = 100.0  # nominal sample rate [Hz]
FFT_N = 512  # samples per spectrum (5.12 s, about 0.2 Hz resolution)
SMOOTH = 0.03  # 0..1, lower = smoother spectrum

accel_calib = np.load("data/sixpos/calib_accel.npz")
K_inv = accel_calib["K_inv"]

m = np.load("data/bias_gyro/thermal_model.npz")
T_REF = float(m["T0"])
T_MIN = float(m["T_min"]) if "T_min" in m.files else -np.inf  # older files lack these
T_MAX = float(m["T_max"]) if "T_max" in m.files else np.inf
C_G = [m["c_gx"], m["c_gy"], m["c_gz"]]  # highest power first, as np.polyval expects

ser = serial.Serial(PORT, BAUD, timeout=0.01)
time.sleep(2)
ser.reset_input_buffer()

# Rolling buffers
t = np.zeros(WINDOW)
gx = np.zeros(WINDOW)
gy = np.zeros(WINDOW)
gz = np.zeros(WINDOW)
ax = np.zeros(WINDOW)
ay = np.zeros(WINDOW)
az = np.zeros(WINDOW)
tc = np.zeros(WINDOW)
filled = 0
t0 = None

# --- GUI ---
app = pg.mkQApp("IMU Live e")
win = pg.GraphicsLayoutWidget(show=True, title="IMU Live (MPU6500)")
win.resize(1100, 750)

p1 = win.addPlot(title="Gyro (°/s)")
p1.showGrid(x=True, y=True)
p1.addLegend()
cgx = p1.plot(pen="r", name="gx")
cgy = p1.plot(pen="g", name="gy")
cgz = p1.plot(pen="b", name="gz")

win.nextRow()
p2 = win.addPlot(title="Accel (g)")
p2.showGrid(x=True, y=True)
p2.addLegend()
cax = p2.plot(pen="r", name="ax")
cay = p2.plot(pen="g", name="ay")
caz = p2.plot(pen="b", name="az")

win.nextRow()
p3 = win.addPlot(title="Temperature (°C)")
p3.showGrid(x=True, y=True)
ct = p3.plot(pen="r")

freqs = np.fft.rfftfreq(FFT_N, 1.0 / FS)
spec = {"gx": None, "gy": None, "gz": None}  # smoothed spectra


def psd(x):
    """One-sided amplitude density in (input units)/sqrt(Hz)."""
    x = x - x.mean()
    w = np.hanning(len(x))
    X = np.fft.rfft(x * w)
    return np.sqrt(2.0 / (FS * np.sum(w**2))) * np.abs(X)


def smooth(name, new):
    old = spec[name]
    spec[name] = new if old is None else (1 - SMOOTH) * old + SMOOTH * new
    return spec[name]


win.nextRow()
p4 = win.addPlot(title="Gyro spectrum (°/s per √Hz)")
p4.showGrid(x=True, y=True)
p4.setLogMode(x=True, y=True)
p4.addLegend()
sgx = p4.plot(pen="r", name="gx")
sgy = p4.plot(pen="g", name="gy")
sgz = p4.plot(pen="b", name="gz")


def correct_accel(raw_ax, raw_ay, raw_az):
    a_meas = np.array([raw_ax, raw_ay, raw_az]) / SENS_ACCEL
    return (K_inv @ np.append(a_meas, 1.0))[:3]


T_filt = None
warned = False


CAL_N = 500  # 5 s at 100 Hz; keep the board still at startup
cal_buf = []
offset = np.zeros(3)
calibrated = False


def correct_gyro(raw_gx, raw_gy, raw_gz, raw_temp):
    global T_filt, warned, offset, calibrated
    T = raw_temp / 333.87 + 21.0
    T_filt = T if T_filt is None else 0.98 * T_filt + 0.02 * T

    x = np.clip(T_filt, T_MIN, T_MAX) - T_REF
    bias = np.array([np.polyval(c, x) for c in C_G])
    g = np.array([raw_gx, raw_gy, raw_gz]) / SENS_GYRO - bias

    if not calibrated:
        cal_buf.append(g)
        if len(cal_buf) >= CAL_N:
            buf = np.array(cal_buf)
            if buf.std(axis=0).max() < 0.15:  # reject if it moved
                offset = buf.mean(axis=0)
                calibrated = True
                print("startup offset:", np.round(offset, 3))
            else:
                print("motion during startup calibration, retrying")
                cal_buf.clear()
        return g
    return g - offset


def update():
    global filled, t0

    new = 0
    while ser.in_waiting:
        line = ser.readline().decode("ascii", errors="ignore").strip()
        if not line or line.startswith("#"):
            continue
        parts = line.split(",")
        if len(parts) != 9:
            continue
        try:
            t_ms, jit, axv, ayv, azv, gxv, gyv, gzv, tv = map(int, parts)
        except ValueError:
            continue

        if t0 is None:
            t0 = t_ms

        accel_true = correct_accel(axv, ayv, azv)
        gyro_true = correct_gyro(gxv, gyv, gzv, tv)
        # Roll buffers
        t[:-1] = t[1:]
        t[-1] = (t_ms - t0) / 1000.0
        gx[:-1] = gx[1:]
        gx[-1] = gyro_true[0]
        gy[:-1] = gy[1:]
        gy[-1] = gyro_true[1]
        gz[:-1] = gz[1:]
        gz[-1] = gyro_true[2]
        ax[:-1] = ax[1:]
        ax[-1] = accel_true[0]
        ay[:-1] = ay[1:]
        ay[-1] = accel_true[1]
        az[:-1] = az[1:]
        az[-1] = accel_true[2]
        tc[:-1] = tc[1:]
        tc[-1] = tv / 333.87 + 21
        new += 1

    if new == 0:
        return

    filled = min(filled + new, WINDOW)
    sl = slice(WINDOW - filled, WINDOW)

    cgx.setData(t[sl], gx[sl])
    cgy.setData(t[sl], gy[sl])
    cgz.setData(t[sl], gz[sl])
    cax.setData(t[sl], ax[sl])
    cay.setData(t[sl], ay[sl])
    caz.setData(t[sl], az[sl])
    ct.setData(t[sl], tc[sl])
    if filled >= FFT_N:
        sgx.setData(freqs[1:], smooth("gx", psd(gx[-FFT_N:]))[1:])
        sgy.setData(freqs[1:], smooth("gy", psd(gy[-FFT_N:]))[1:])
        sgz.setData(freqs[1:], smooth("gz", psd(gz[-FFT_N:]))[1:])


timer = QtCore.QTimer()
timer.timeout.connect(update)
timer.start(50)  # 20 Hz visual refresh, plenty for 100 Hz data

app.exec()
