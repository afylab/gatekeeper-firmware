import numpy as np
from scipy.optimize import curve_fit
import matplotlib.pyplot as plt
DT = 82e-6

# ---------- 1. load ----------
y_all = np.loadtxt(r"C:\Users\Kapitza\Desktop\basel_test\data\adc_readings.txt")
t_all = np.arange(len(y_all)) * DT

# ---------- 2. keep the converged tail ----------
# The first half of the run contains lock + learning transients; the tail is
# steady state, which is what a constant-parameter sine model can describe.
half = len(y_all) // 2
y, t = y_all[half:], t_all[half:]

# ---------- 3. robust glitch rejection ----------
# Median absolute deviation (MAD) instead of std: the std itself gets inflated
# by the very spikes we are trying to remove, so a std-based cut can fail to
# cut anything. MAD ignores outliers by construction. 1.4826*MAD ~ sigma for
# gaussian noise; anything beyond 8 sigma of the median is discarded.
med = np.median(y)
sigma = 1.4826 * np.median(np.abs(y - med)) + 1e-12
keep = np.abs(y - med) < 8 * sigma
n_dropped = np.count_nonzero(~keep)
y, t = y[keep], t[keep]
print(f"dropped {n_dropped} glitch sample(s)")

# ---------- 4. initial guesses ----------
def sine(t, A, f, phi, C):
    return A * np.sin(2 * np.pi * f * t + phi) + C

# Frequency: the tallest FFT bin (excluding DC) of the mean-removed signal.
spec = np.abs(np.fft.rfft(y - y.mean()))
freqs = np.fft.rfftfreq(len(y), d=DT)
f0 = freqs[1:][np.argmax(spec[1:])]

# Amplitude: for a pure sine, std = A/sqrt(2), so A ~ sqrt(2)*std.
# Phase: unknown -- we simply try several and keep the best fit, because
# curve_fit can fall into a local minimum if the phase guess is ~180 deg off.
best = None
for phi0 in np.linspace(0, 2 * np.pi, 8, endpoint=False):
    p0 = [np.sqrt(2) * np.std(y), f0, phi0, y.mean()]
    try:
        popt, pcov = curve_fit(sine, t, y, p0=p0)
    except RuntimeError:        # this phase guess failed to converge; try next
        continue
    resid = np.sum((y - sine(t, *popt)) ** 2)
    if best is None or resid < best[2]:
        best = (popt, pcov, resid)

if best is None:
    raise SystemExit("fit failed for every starting phase - is the data periodic?")
popt, pcov, _ = best
A, f, phi, C = popt

# Normalize the sign convention: report A >= 0 with phase in [0, 2*pi).
if A < 0:
    A, phi = -A, phi + np.pi
phi %= 2 * np.pi

# ---------- 5. report and plot ----------
print(f"amplitude A     = {A*1e3:.4f} mV")
print(f"frequency f     = {f:.4f} Hz")
print(f"phase phi       = {phi:.4f} rad")
print(f"offset C        = {C*1e3:.4f} mV")

# Honesty check: if the fitted amplitude is not clearly above the noise floor,
# the loop cancelled the wave to below noise and A should be read as an upper
# bound, not a measurement.
if A < 2 * sigma:
    print(f"note: A is below ~2x the noise level ({sigma*1e3:.3f} mV rms) -- "
          "residual sine is buried in noise")

plt.plot(t, y, "-", ms=2, label="ADC data")
plt.plot(t, sine(t, A, f, phi, C), "r", lw=1.5,
         label=f"fit: {A*1e3:.2f} mV @ {f:.2f} Hz")
plt.xlabel("Time (s)")
plt.ylabel("ADC Voltage (V)")
plt.legend()
plt.title("ADC Reading/Sine of Best Fit")
plt.tight_layout()
plt.show()