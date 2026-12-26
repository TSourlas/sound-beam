"""Reference implementation of the RP2350 audio chain (mirrors fw/common/dsp/beam_dsp.c).

Linear filters are vectorised with scipy; the recursive nonlinear blocks (envelope followers,
limiter, adaptive carrier) are written as explicit sample loops in the same order as the C code
so the host unit test can compare the two sample by sample.
"""
import math
import numpy as np
from scipy import signal
from scipy.ndimage import maximum_filter1d
from . import params as P


# ------------------------------------------------------------------ filter design helpers

def rbj(kind, f0, fs, gain_db=0.0, q=0.7071):
    """RBJ audio-EQ-cookbook biquad -> sos row [b0 b1 b2 1 a1 a2]."""
    A = 10 ** (gain_db / 40.0)
    w0 = 2 * math.pi * f0 / fs
    cw, sw = math.cos(w0), math.sin(w0)
    alpha = sw / (2 * q)
    if kind == 'peak':
        b = [1 + alpha * A, -2 * cw, 1 - alpha * A]
        a = [1 + alpha / A, -2 * cw, 1 - alpha / A]
    elif kind == 'lowshelf':
        sa = 2 * math.sqrt(A) * alpha
        b = [A * ((A + 1) - (A - 1) * cw + sa), 2 * A * ((A - 1) - (A + 1) * cw), A * ((A + 1) - (A - 1) * cw - sa)]
        a = [(A + 1) + (A - 1) * cw + sa, -2 * ((A - 1) + (A + 1) * cw), (A + 1) + (A - 1) * cw - sa]
    elif kind == 'highshelf':
        sa = 2 * math.sqrt(A) * alpha
        b = [A * ((A + 1) + (A - 1) * cw + sa), -2 * A * ((A - 1) + (A + 1) * cw), A * ((A + 1) + (A - 1) * cw - sa)]
        a = [(A + 1) - (A - 1) * cw + sa, 2 * ((A - 1) - (A + 1) * cw), (A + 1) - (A - 1) * cw - sa]
    else:
        raise ValueError(kind)
    return np.array([b[0] / a[0], b[1] / a[0], b[2] / a[0], 1.0, a[1] / a[0], a[2] / a[0]])


def design_input_filters(fs=P.FS_IN):
    hpf = signal.butter(4, P.HPF_HZ, 'highpass', fs=fs, output='sos')
    bass_bp = np.vstack([signal.butter(2, P.BASS_BP_LO_HZ, 'highpass', fs=fs, output='sos'),
                         signal.butter(4, P.BASS_BP_HI_HZ, 'lowpass', fs=fs, output='sos')])
    bass_out = np.vstack([signal.butter(2, P.BASS_OUT_HP_HZ, 'highpass', fs=fs, output='sos'),
                          signal.butter(2, P.BASS_OUT_LP_HZ, 'lowpass', fs=fs, output='sos')])
    return dict(hpf=hpf, bass_bp=bass_bp, bass_out=bass_out)


def preemph_sos(pe_params, fs=P.FS_IN):
    """pe_params = (f_ls, g_ls, q_ls, f_pk, g_pk, q_pk, f_hs, g_hs, q_hs, g_lin_db)."""
    f1, g1, q1, f2, g2, q2, f3, g3, q3, g0 = pe_params
    sos = np.vstack([rbj('lowshelf', f1, fs, g1, q1), rbj('peak', f2, fs, g2, q2), rbj('highshelf', f3, fs, g3, q3)])
    sos[0, :3] *= 10 ** (g0 / 20)
    return sos


def resampler_table(taps=P.RS_TAPS, phases=P.RS_PHASES, fs_in=P.FS_IN, fc=P.RS_CUTOFF_HZ, beta=P.RS_KAISER_BETA):
    """h[p][k] = hc(p/phases - taps/2 + k), p = 0..phases (phases+1 rows, for interpolation)."""
    half = taps // 2
    tab = np.zeros((phases + 1, taps))
    for p in range(phases + 1):
        tau = p / phases - half + np.arange(taps)      # in input samples, |tau| <= half
        fcn = fc / fs_in
        h = 2 * fcn * np.sinc(2 * fcn * tau)
        w = np.i0(beta * np.sqrt(np.clip(1 - (tau / half) ** 2, 0, 1))) / np.i0(beta)
        tab[p] = h * w
    tab /= tab.sum(axis=1, keepdims=True)              # unity DC gain on every phase
    return tab


def coef(tau_s, fs):
    return 1.0 - math.exp(-1.0 / (tau_s * fs))


# ------------------------------------------------------------------ blocks

def psycho_bass(x, filt, fs=P.FS_IN, gain=P.BASS_GAIN):
    b = signal.sosfilt(filt['bass_bp'], x)
    aa, ar = coef(P.BASS_ENV_ATT_S, fs), coef(P.BASS_ENV_REL_S, fs)
    e = 0.0
    h = np.empty_like(b)
    g2, g3, g4 = P.BASS_H
    for n in range(len(b)):
        ab = abs(b[n])
        e += (aa if ab > e else ar) * (ab - e)
        u = b[n] / (e + 1e-6)
        u = min(1.0, max(-1.0, u))
        u2 = u * u
        t2 = 2 * u2 - 1
        t3 = (4 * u2 - 3) * u
        t4 = 8 * u2 * (u2 - 1) + 1
        h[n] = (g2 * t2 + g3 * t3 + g4 * t4) * e
    return gain * signal.sosfilt(filt['bass_out'], h)


def limiter(x, fs=P.FS_IN):
    L = P.LIM_LOOKAHEAD
    pk = _window_max(np.abs(x), L + 1)
    aa, ar = coef(P.LIM_ATT_S, fs), coef(P.LIM_REL_S, fs)
    g = 1.0
    y = np.empty_like(x)
    xd = np.concatenate([np.zeros(L), x])
    for n in range(len(x)):
        gt = 1.0 if pk[n] <= P.LIM_THRESH else P.LIM_THRESH / pk[n]
        g += (aa if gt < g else ar) * (gt - g)
        v = g * xd[n]
        y[n] = 1.0 if v > 1.0 else (-1.0 if v < -1.0 else v)
    return y


def _window_max(a, w):
    """max over a[n-w+1 .. n] (causal window, zeros before the start)."""
    ap = np.concatenate([np.zeros(w - 1), a])
    return maximum_filter1d(ap, size=w, origin=(w - 1) // 2)[w - 1:] if w > 1 else a.copy()


def resample(x, step, tab=None, t0=0.0):
    """Fractional polyphase resampler, constant step (input samples per output sample)."""
    if tab is None:
        tab = resampler_table()
    taps = tab.shape[1]
    half = taps // 2
    phases = tab.shape[0] - 1
    xp = np.concatenate([np.zeros(half), x, np.zeros(half)])   # xp[j + half] = x[j]
    n_out = int((len(x) - 1 - t0) / step)
    y = np.empty(n_out)
    t = t0
    for n in range(n_out):
        i = int(math.floor(t))
        mu = t - i
        pf = mu * phases
        p = int(pf)
        fr = pf - p
        h = tab[p] * (1 - fr) + tab[p + 1] * fr
        # y = sum_k h[k] * x[i + half - k]
        seg = xp[i + 2 * half - np.arange(taps)]
        y[n] = np.dot(h, seg)
        t += step
    return y


def modulate(s, mode='sram_adaptive', fs=P.FS_MOD, apod=P.APOD, g_exp=1.0, fade=True):
    """Return dict with carrier term c, envelope E (0..1) and per-zone amplitude A[z]."""
    s = np.clip(s, -1.0, 1.0)
    D = P.MOD_LOOKAHEAD
    pk = _window_max(np.abs(s), D + 1)
    sd = np.concatenate([np.zeros(D), s])[:len(s)]
    aa, ar = coef(P.CAR_ATT_S, fs), coef(P.CAR_REL_S, fs)
    thr = 10 ** (P.SILENCE_DBFS / 20)
    hold_n = int(P.SILENCE_HOLD_S * fs)
    dn, up = 1.0 / (P.FADE_OUT_S * fs), 1.0 / (P.FADE_IN_S * fs)
    c = P.CAR_FLOOR
    gf = 0.0 if fade else 1.0
    quiet = hold_n
    cs = np.empty_like(s)
    E = np.empty_like(s)
    for n in range(len(s)):
        ct = min(1.0, max(P.CAR_FLOOR, P.CAR_MARGIN * pk[n]))
        c += (aa if ct > c else ar) * (ct - c)
        if mode == 'sram_adaptive':
            e2 = 0.5 * (c + sd[n])
        elif mode == 'sram':
            e2 = 0.5 * (1.0 + sd[n])
        elif mode == 'dsb':
            e = (1.0 + P.DSB_M * sd[n]) / (1.0 + P.DSB_M)
            e2 = e * e
        else:
            raise ValueError(mode)
        e2 = min(1.0, max(0.0, e2))
        if fade:
            quiet = 0 if abs(s[n]) >= thr else quiet + 1
            gf = min(1.0, gf + up) if quiet < hold_n else max(0.0, gf - dn)
        cs[n] = c
        E[n] = math.sqrt(e2) * gf * g_exp
    A = np.outer(np.asarray(apod), E)
    return dict(c=cs, E=E, A=A)


def theta_cycles(A, p_cycles=P.P_CYCLES, cap=1.0):
    """Predistortion: desired fundamental amplitude (0..1) -> leg phase difference in sysclk cycles."""
    a = np.clip(A, 0.0, cap)
    return np.rint(p_cycles / math.pi * np.arcsin(a)).astype(np.int64)


def theta_joint(A, weights=P.APOD, p_cycles=P.P_CYCLES):
    """Joint rounding across zones (what the firmware does): per frame, floor every zone's theta,
    then round up the subset of zones (16 candidates for 4 zones) whose summed on-axis amplitude
    best matches the requested one. Same subset order and tie-break as the C code.
    """
    A = np.clip(np.atleast_2d(A), 0.0, 1.0)
    nz, nk = A.shape
    w = np.asarray(weights, dtype=float)
    w = w / w.sum()
    tf = np.floor(p_cycles / math.pi * np.arcsin(A)).astype(np.int64)
    tf = np.minimum(tf, p_cycles // 2 - 1)
    base = np.sin(math.pi * tf / p_cycles)
    up = np.sin(math.pi * (tf + 1) / p_cycles)
    r = (w[:, None] * (A - base)).sum(axis=0)              # residual to distribute
    masks = np.array([[(m >> z) & 1 for z in range(nz)] for m in range(1 << nz)])   # [16, nz]
    d = np.einsum('mz,zk->mk', masks.astype(float), w[:, None] * (up - base))   # [16, nk]
    j = np.argmin(np.abs(r[None, :] - d), axis=0)
    return tf + masks[j].T


def leg_words(theta, trim=P.ZONE_PHASE_TRIM_CYCLES, half=P.HALF_P, ovh=P.PIO_LOOP_OVERHEAD):
    """theta[z, k] -> PIO words[2z+leg, k] (leg 0 = A, 1 = B), same algorithm as the C code.

    Word k of a leg = (hi-2) | (lo-2) << 16 for that leg's carrier cycle that ends at the
    edge position of frame k+1. Edge offsets: A = trim + ceil(theta/2), B = trim - floor(theta/2).
    """
    nz, nk = theta.shape
    words = np.zeros((2 * nz, nk), dtype=np.uint32)
    for z in range(nz):
        eA = trim[z] + (theta[z] + 1) // 2
        eB = trim[z] - theta[z] // 2
        for leg, e in enumerate((eA, eB)):
            prev = np.concatenate([[e[0]], e[:-1]])
            d = e - prev
            hi = half + np.floor_divide(d, 2)
            lo = half + d - np.floor_divide(d, 2)
            words[2 * z + leg] = ((hi - ovh) & 0xFFFF) | (((lo - ovh) & 0xFFFF) << 16)
    return words


class Chain:
    """Whole chain at FS_IN -> FS_MOD. pe_params from the pre-emphasis fit (None = flat)."""

    def __init__(self, pe_params=None, bass=True, hpf=True, mode='sram_adaptive', fs_in=P.FS_IN):
        self.fs_in = fs_in
        self.filt = design_input_filters(fs_in)
        self.pe = preemph_sos(pe_params, fs_in) if pe_params is not None else None
        self.bass, self.hpf, self.mode = bass, hpf, mode
        self.tab = resampler_table(fs_in=fs_in)

    def front(self, x, volume=1.0):
        x = np.asarray(x, dtype=float) * volume
        y = signal.sosfilt(self.filt['hpf'], x) if self.hpf else x.copy()
        if self.bass:
            y = y + psycho_bass(x, self.filt, self.fs_in)
        if self.pe is not None:
            y = signal.sosfilt(self.pe, y)
        return y

    def run(self, x, volume=1.0, limit=True, fade=False, g_exp=1.0):
        y = self.front(x, volume)
        if limit:
            y = limiter(y, self.fs_in)
        s = resample(y, self.fs_in / P.FS_MOD, self.tab)
        m = modulate(s, self.mode, fade=fade, g_exp=g_exp)
        m['front'] = y
        m['s'] = s
        return m
