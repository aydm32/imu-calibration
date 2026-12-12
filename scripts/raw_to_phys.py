import numpy as np
import pandas as pd

SENS_GYRO = 131.0
SENS_ACCEL = 16384.0

# change with your target file
df = pd.read_csv("data/bias_gyro/bias_120s.csv")

# Convert in place (new columns)
df["ax"] = df["ax"] / SENS_ACCEL
df["ay"] = df["ay"] / SENS_ACCEL
df["az"] = df["az"] / SENS_ACCEL
df["gx"] = df["gx"] / SENS_GYRO
df["gy"] = df["gy"] / SENS_GYRO
df["gz"] = df["gz"] / SENS_GYRO
df["temp"] = df["temp"] / 333.87 + 21

df.to_csv("data/bias_gyro/bias_120s_phys.csv", index=False)

print(df.describe())
