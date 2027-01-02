import pandas as pd
import numpy as np
import matplotlib.pyplot as plt

file = 'mpu6050.data.500Hz.csv'  # Replace with your CSV file path
sample_rate = 0.02  # Sample rate in seconds (100 Hz)

df = pd.read_csv(file)

df.columns = ['ax', 'ay', 'az', 'gx', 'gy', 'gz']
df['time'] = np.arange(len(df)) * sample_rate  # seconds
df['time_min'] = df['time'] / 60              # minutes
df.plot(x='time', y=['ax', 'gx', 'ay', 'gy', 'az', 'gz'], subplots=True, layout=(3, 2), grid=True, figsize=(10, 8))
plt.suptitle('MPU6050 Sensor Data')
plt.show()

df.plot(
    x='time_min',
    y=['ax', 'gx', 'ay', 'gy', 'az', 'gz'],
    subplots=True,
    layout=(3, 2),
    grid=True,
    figsize=(10, 8)
)
plt.suptitle('MPU6050 Sensor Data in minutes')
plt.show()

# Fourier Transform for frequency analysis
n = len(df)
freq = np.fft.rfftfreq(n, d=sample_rate)
fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(12, 5))

for ax, cols in [(ax1, ["ax", "ay", "az"]), (ax2, ["gx", "gy", "gz"])]:
    for col in cols:
        ax.loglog(freq, np.abs(np.fft.rfft(df[col])), label=col)
    ax.legend()
    ax.grid()

plt.show()
