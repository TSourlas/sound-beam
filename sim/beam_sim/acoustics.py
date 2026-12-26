"""Drive -> radiated envelope -> Berktay self-demodulation, plus measurement helpers."""
import math
import numpy as np
from scipy import signal
from . import params as P
from . import transducer as T

UP = 10                                 # complex-envelope oversampling (40 kHz -> 400 kHz)
FS_BB = P.FS_MOD * UP


def envelope_from_theta(theta, p_cycles=P.P_CYCLES, weights=None):
    """On-axis complex envelope (per carrier frame) of the summed zones from integer theta.

    Fundamental of the leg difference = sin(pi*theta/P). Odd theta puts the pair centre half a
    cycle late (A = +ceil, B = -floor), i.e. a common phase of pi/P.
    """
    theta = np.atleast_2d(theta)
    nz = theta.shape[0]
    w = np.ones(nz) / nz if weights is None else np.asarray(weights) / np.sum(weights)
    a = np.sin(np.pi * theta / p_cycles) * np.exp(1j * np.pi * (theta % 2) / p_cycles)
    return (w[:, None] * a).sum(axis=0)


def envelope_ideal(A, weights=None):
    A = np.atleast_2d(A)
    nz = A.shape[0]
    w = np.ones(nz) / nz if weights is None else np.asarray(weights) / np.sum(weights)
    return (w[:, None] * A).sum(axis=0).astype(complex)


def radiate(env_frames, l_match=None, transducer=True):
    """Zero-order-hold to FS_BB, then the zone's baseband-equivalent filter (FFT, circular)."""
    x = np.repeat(env_frames, UP)
    if not transducer:
        return x
    if l_match is None:
        l_match = P.l_match_conjugate()
    n = len(x)
    h = T.baseband_filter(n, FS_BB, l_match)
    return np.fft.ifft(np.fft.fft(x) * h)


def berktay(env_bb, fs_out=48_000, f_lp=20_000.0):
    """p_audio ~ d^2/dt^2 |env|^2, band-limited to f_lp and resampled to fs_out.

    Scale: an ideal SRAM envelope E^2 = (1 + sin(2*pi*1k*t))/2 gives amplitude 1 at 1 kHz.
    """
    e2 = np.abs(env_bb) ** 2
    n = len(e2)
    f = np.fft.rfftfreq(n, 1.0 / FS_BB)
    X = np.fft.rfft(e2 - e2.mean())
    w = 2 * np.pi * f
    w_ref = 2 * np.pi * 1000.0
    X *= -(w / w_ref) ** 2 * 2.0          # 2.0: E^2 audio term is s/2
    X[f > f_lp] = 0.0
    y = np.fft.irfft(X, n)
    g = math.gcd(int(fs_out), int(FS_BB))
    return signal.resample_poly(y, int(fs_out) // g, int(FS_BB) // g)


def tone_metrics(y, fs, f0, nharm=9, skip_s=0.15, f_hi=16_000.0):
    """Return (fundamental amplitude, THD, THD+N) of y on a steady segment (Blackman-Harris)."""
    seg = y[int(skip_s * fs):]
    n = len(seg)
    w = signal.windows.blackmanharris(n)
    X2 = np.abs(np.fft.rfft(seg * w)) ** 2
    f = np.fft.rfftfreq(n, 1.0 / fs)
    df = f[1]
    norm = 4.0 / (n * np.sum(w ** 2))          # sum over a lobe of |X|^2 * norm = amplitude^2

    def band_pow(fc, half_bins=5):
        k = int(round(fc / df))
        lo, hi = max(k - half_bins, 0), min(k + half_bins + 1, len(X2))
        return float(np.sum(X2[lo:hi])) * norm

    p1 = band_pow(f0)
    ph = sum(band_pow(h * f0) for h in range(2, nharm + 1) if h * f0 < f_hi)
    mask = (f > 40.0) & (f < f_hi)
    ptot = float(np.sum(X2[mask])) * norm
    thd = math.sqrt(ph / p1) if p1 > 0 else float('nan')
    thdn = math.sqrt(max(ptot - p1, 0.0) / p1) if p1 > 0 else float('nan')
    return math.sqrt(p1), thd, thdn


def drive_waveform(theta_z, trim=0, p_cycles=P.P_CYCLES):
    """Exact differential leg waveform (A-B: -1/0/+1) at sysclk resolution for one zone.

    Same edge bookkeeping as dsp.leg_words(): rising edge of frame k at k*P + e_k, the fall
    inside cycle k at r_k + P/2 + floor((e_{k+1}-e_k)/2).
    """
    theta_z = np.asarray(theta_z, dtype=np.int64)
    nk = len(theta_z)
    half = p_cycles // 2
    n = (nk - 1) * p_cycles
    out = np.zeros(n, dtype=np.int8)
    off = p_cycles // 4 + 1
    for leg, sign in ((0, 1), (1, -1)):
        e = trim + ((theta_z + 1) // 2 if leg == 0 else -(theta_z // 2))
        r = np.arange(nk) * p_cycles + e + off
        d = np.diff(e)
        f = r[:-1] + half + np.floor_divide(d, 2)
        lvl = np.zeros(n + 2 * p_cycles, dtype=np.int32)
        np.add.at(lvl, r, 1)
        np.add.at(lvl, f, -1)
        wave = np.cumsum(lvl)[:n].astype(np.int8)
        out += sign * wave
    return out
