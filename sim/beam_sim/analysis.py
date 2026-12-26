"""The experiments that run_all.py plots."""
import math
import numpy as np
from scipy import signal, optimize
from . import params as P
from . import transducer as T
from . import dsp
from . import acoustics as A

FS_OUT = 48_000


# ------------------------------------------------------------------ modulator-level helpers

def drive_and_listen(z_or_E, transducer=True, p_cycles=P.P_CYCLES, quantize=True, l_match=None):
    """Envelope per frame (real E or complex z, |.|<=1) -> polar drive -> radiate -> Berktay."""
    z = np.asarray(z_or_E)
    a = np.clip(np.abs(z), 0, 1)
    ph = np.angle(z) if np.iscomplexobj(z) else 0.0
    Az = np.outer(P.APOD, a)
    if quantize == 'independent':
        th = dsp.theta_cycles(Az, p_cycles)
        env = A.envelope_from_theta(th, p_cycles, weights=np.array(P.APOD))
    elif quantize:
        th = dsp.theta_joint(Az, P.APOD, p_cycles)
        env = A.envelope_from_theta(th, p_cycles, weights=np.array(P.APOD))
    else:
        env = A.envelope_ideal(Az, weights=np.array(P.APOD))
    env = env * np.exp(1j * ph)
    return A.berktay(A.radiate(env, l_match=l_match, transducer=transducer), FS_OUT)


def envelope_for(s, mode, margin=None):
    """Modulator output for a 40 kHz-rate audio signal s (no fade)."""
    if mode == 'ssb':
        return 0.5 + 0.5 * np.conj(signal.hilbert(s))
    old = P.CAR_MARGIN
    if margin is not None:
        P.CAR_MARGIN = margin
    try:
        return dsp.modulate(s, mode, fade=False)['E']
    finally:
        P.CAR_MARGIN = old


def tone(f0, amp, dur=0.6, fs=P.FS_MOD):
    t = np.arange(int(dur * fs)) / fs
    return amp * np.sin(2 * np.pi * f0 * t)


# ------------------------------------------------------------------ 1. composite response

def composite_response(freqs, transducer=True, amp=0.05, quantize=False):
    """Small-signal on-axis audio response (dB re ideal SRAM 1 kHz full scale)."""
    out = []
    for f0 in freqs:
        y = drive_and_listen(envelope_for(tone(f0, amp), 'sram'), transducer, quantize=quantize)
        a, _, _ = A.tone_metrics(y, FS_OUT, f0)
        out.append(20 * math.log10(a / amp))
    return np.array(out)


def fit_preemphasis(freqs, resp_db, max_boost_db=P.PREEMPH_MAX_BOOST_DB,
                    lo=P.PREEMPH_FIT_LO_HZ, hi=P.PREEMPH_FIT_HI_HZ, fs=P.FS_IN):
    """Cut-only EQ that flattens the composite response down to (max - max_boost_db).

    Returns (params, target_db(f), achieved_db(f)). Gain is <= 0 dB everywhere (no added clipping).
    """
    level = resp_db[(freqs >= lo) & (freqs <= hi)].max() - max_boost_db
    target = np.minimum(0.0, level - resp_db)
    target[freqs < lo] = target[np.argmin(np.abs(freqs - lo))]
    target[freqs > hi] = target[np.argmin(np.abs(freqs - hi))]
    wfit = (freqs >= 0.6 * lo) & (freqs <= 1.2 * hi)

    def eq_db(p, f):
        sos = dsp.preemph_sos(p, fs)
        _, h = signal.sosfreqz(sos, worN=f, fs=fs)
        return 20 * np.log10(np.abs(h) + 1e-12)

    def resid(p):
        return (eq_db(p, freqs) - target)[wfit]

    p0 = [600.0, 10.0, 0.6, 2500.0, -3.0, 0.8, 4000.0, -10.0, 0.6, 0.0]
    lb = [150, -6, 0.3, 500, -18, 0.3, 1000, -30, 0.3, -30]
    ub = [3000, 30, 1.5, 12000, 12, 4.0, 14000, 6, 1.5, 6]
    r = optimize.least_squares(resid, p0, bounds=(lb, ub))
    p = r.x
    # enforce cut-only: shift so the max gain over 20 Hz..20 kHz is 0 dB
    fgrid = np.geomspace(20, 20000, 400)
    p[9] -= eq_db(p, fgrid).max()
    return p, target, eq_db(p, freqs)


# ------------------------------------------------------------------ 2. distortion

def thd_vs_level(f0, levels, modes, transducer=True):
    res = {}
    for name, mode, margin in modes:
        rows = []
        for lv in levels:
            y = drive_and_listen(envelope_for(tone(f0, lv), mode, margin), transducer)
            a, thd, thdn = A.tone_metrics(y, FS_OUT, f0)
            rows.append((20 * math.log10(a), thd, thdn))
        res[name] = np.array(rows)
    return res


MT_FREQS = np.array([310, 450, 630, 890, 1250, 1770, 2510, 3530, 5010, 7070])


def multitone(dur=0.8, fs=P.FS_MOD, seed=1, pe_sos40=None):
    rng = np.random.default_rng(seed)
    t = np.arange(int(dur * fs)) / fs
    ph = rng.uniform(0, 2 * np.pi, len(MT_FREQS))
    x = np.sum(np.sin(2 * np.pi * MT_FREQS[:, None] * t + ph[:, None]), axis=0)
    if pe_sos40 is not None:
        x = signal.sosfilt(pe_sos40, x)
    return x / np.abs(x).max()


def multitone_distortion(y, fs=FS_OUT, skip=0.3):
    seg = y[int(skip * fs):]
    n = len(seg)
    w = signal.windows.blackmanharris(n)
    X = np.abs(np.fft.rfft(seg * w)) ** 2
    f = np.fft.rfftfreq(n, 1.0 / fs)
    tone_m = np.zeros_like(f, bool)
    for ft in MT_FREQS:
        tone_m |= np.abs(f - ft) <= 8
    band = (f > 150) & (f < 12000)
    return 10 * np.log10(X[band & ~tone_m].sum() / X[tone_m].sum()), 10 * np.log10(X[tone_m].sum())


def carrier_rms_db(E):
    return 20 * math.log10(np.sqrt(np.mean(np.abs(E) ** 2)) + 1e-12)


# ------------------------------------------------------------------ 3. PIO quantisation

def quantisation_study(f0=1000.0, amps=(0.3, 0.1, 0.03, 0.01), modes=(('sram', None), ('sram_adaptive', 2.0))):
    """THD+N of a tone: ideal theta vs quantised (independent / joint rounding) at 150 and 300 MHz."""
    out = {}
    for mode, k in modes:
        for amp in amps:
            E = envelope_for(tone(f0, amp, 0.6), mode, k)
            row = {'ideal': A.tone_metrics(drive_and_listen(E, True, quantize=False), FS_OUT, f0)[2]}
            for clk in (150e6, 300e6):
                pc = int(round(clk / P.F_CARRIER))
                row[f'{clk/1e6:.0f}MHz_indep'] = A.tone_metrics(drive_and_listen(E, True, p_cycles=pc, quantize='independent'), FS_OUT, f0)[2]
                row[f'{clk/1e6:.0f}MHz_joint'] = A.tone_metrics(drive_and_listen(E, True, p_cycles=pc, quantize=True), FS_OUT, f0)[2]
            out[f'{mode}{"" if k is None else "_k" + str(k)}@{20*math.log10(amp):.0f}dB'] = row
    return out


def resolution_numbers(p_cycles=P.P_CYCLES):
    dth = 2 * math.pi / p_cycles
    a_min = math.sin(dth / 2)
    # amplitude step at A: dA = cos(theta/2) * dtheta/2; rms error of uniform quantiser
    return dict(
        P_cycles=p_cycles,
        t_res_ns=1e9 / (p_cycles * P.F_CARRIER),
        theta_step_deg=360.0 / p_cycles,
        A_min=a_min, A_min_db=20 * math.log10(a_min),
        A_step_max=dth / 2,
        A_noise_rms_db=20 * math.log10(dth / 2 / math.sqrt(12)),
        bits_equiv=math.log2(1 / (dth / 2)),
    )


# ------------------------------------------------------------------ 4. clock drift / adaptive resampling

def drift_loop(ppm=+100.0, dur_s=60.0, fs_in=48_000, target_fill=384, kp=None, ki=None, block=40):
    """Simulate the input FIFO fill under a clock mismatch with the PI ratio controller.

    Units: fill in input samples, controller output = relative ratio correction eps.
    Measured once per 1 ms block (40 output frames).
    """
    fs_out = P.FS_MOD
    tb = block / fs_out
    # plant: d(fill)/dt = fs_in * (ppm - eps). Crossover w_c = fs_in*kp; PI zero at w_c/4.
    if kp is None:
        kp = 4e-6       # eps per sample of fill error  -> w_c = 0.19 rad/s (0.03 Hz)
    if ki is None:
        ki = kp * (fs_in * kp / 4) * tb   # per block
    nb = int(dur_s / tb)
    fill = float(target_fill)
    integ = 0.0
    fills, eps_hist = [], []
    fill_f = fill
    for _ in range(nb):
        in_samples = fs_in * (1 + ppm * 1e-6) * tb
        err = fill_f - target_fill
        integ += err
        eps = kp * err + ki * integ
        eps = max(-1e-3, min(1e-3, eps))
        consumed = fs_in * tb * (1 + eps)
        fill += in_samples - consumed
        fill_f += 0.05 * (fill - fill_f)          # 20-block smoothing of the jittery DMA count
        fills.append(fill)
        eps_hist.append(eps)
    return np.arange(nb) * tb, np.array(fills), np.array(eps_hist)


# ------------------------------------------------------------------ 5. beam pattern

def array_geometry(pitch=16.8, half=82.0, corner_r=32.0, margin=8.5):
    """Element centres (m) and zone index. Uses docs/array-elements.csv (the real board) when it
    exists, else a hex grid cropped to the squircle with the centre cell removed."""
    import csv
    from pathlib import Path
    f = Path(__file__).resolve().parents[2] / 'docs' / 'array-elements.csv'
    if f.exists():
        pts, zone = [], []
        for row in csv.DictReader(open(f)):
            if row['kind'] == 'transducer':
                pts.append((float(row['x_mm']) / 1000, float(row['y_mm']) / 1000))
                zone.append(int(row['zone']) - 1)
        return np.array(pts), np.array(zone)
    pts = []
    rows = int(2 * half / (pitch * math.sqrt(3) / 2)) + 2
    for r in range(-rows, rows + 1):
        y = r * pitch * math.sqrt(3) / 2
        xo = (r % 2) * pitch / 2
        for c in range(-rows, rows + 1):
            x = c * pitch + xo
            if abs(x) < 1e-9 and abs(y) < 1e-9:
                continue
            if _inside_squircle(x, y, half - margin, corner_r - margin):
                pts.append((x, y))
    pts = np.array(pts) / 1000.0
    rad = np.hypot(pts[:, 0], pts[:, 1])
    order = np.argsort(rad)
    zone = np.empty(len(pts), int)
    for zi, idx in enumerate(np.array_split(order, P.N_ZONES)):
        zone[idx] = zi
    return pts, zone


def _inside_squircle(x, y, h, r):
    ax, ay = abs(x), abs(y)
    if ax > h or ay > h:
        return False
    if ax > h - r and ay > h - r:
        return math.hypot(ax - (h - r), ay - (h - r)) <= r
    return True


def beam_pattern_phased(pts, zone, weights_z, phase_z, f=P.F_CARRIER, angles_deg=np.linspace(-90, 90, 3601)):
    w = np.asarray(weights_z)[zone] * np.exp(1j * np.asarray(phase_z)[zone])
    return beam_pattern(pts, w, f, angles_deg)


def defocus_phases(pts, zone, focal_m):
    """Zone phases of a diverging lens with focal length focal_m (< 0), from the zone mean r^2."""
    k = 2 * math.pi * P.F_CARRIER / 343.0
    r2 = np.array([np.mean(np.sum(pts[zone == z] ** 2, axis=1)) for z in range(P.N_ZONES)])
    ph = -k * r2 / (2 * focal_m)
    return ph - ph[0]


def beam_pattern(pts, weights, f=P.F_CARRIER, angles_deg=np.linspace(-90, 90, 1801), a_el=0.008):
    k = 2 * math.pi * f / 343.0
    th = np.radians(angles_deg)
    u = np.sin(th)
    phase = np.exp(1j * k * np.outer(u, pts[:, 0]))
    wts = np.asarray(weights, dtype=complex)
    af = np.abs(np.einsum('ij,j->i', phase, wts)) / np.abs(np.sum(np.abs(wts)))
    ka = k * a_el * np.abs(u) + 1e-12
    from scipy.special import j1
    el = np.abs(2 * j1(ka) / ka)
    return angles_deg, af * el


def lobe_stats(ang, patt):
    db = 20 * np.log10(patt / patt.max() + 1e-12)
    i0 = np.argmax(patt)
    # -3 dB full width
    above = np.where(db >= -3)[0]
    bw = ang[above.max()] - ang[above.min()]
    # first null then highest side lobe
    j = i0
    while j + 1 < len(db) and db[j + 1] < db[j]:
        j += 1
    sll = db[j:].max()
    return bw, sll


# ------------------------------------------------------------------ 6. absolute level estimate

def level_estimate(p_surface_db, z=2.0, f_audio=1000.0, area=None, fill=0.75):
    """Very rough on-axis SPL estimate. Returns (primary dB at z, audio dB upper, audio dB Berktay).

    Primary: piston near-field on-axis magnitude + absorption (1.3 dB/m at 40 kHz).
    Audio upper bound: collimated plane-wave growth p = beta*z*w*P0^2/(8 rho c^3) (SRAM E^2=(1+s)/2).
    Audio Berktay far field (absorption-limited): p = beta*P0^2*S*w^2/(16*pi*rho*c^4*alpha*z) * 0.5.
    """
    rho, c, beta = 1.21, 343.0, 1.2
    k = 2 * math.pi * P.F_CARRIER / c
    if area is None:
        pts, _ = array_geometry()
        area = len(pts) * (0.0168 ** 2) * math.sqrt(3) / 2
    a_eff = math.sqrt(area / math.pi)
    P0 = 20e-6 * 10 ** (p_surface_db / 20) * math.sqrt(2) * fill
    alpha_db = 1.3
    alpha = alpha_db / 8.686
    near = 2 * abs(math.sin(k * (math.sqrt(z * z + a_eff * a_eff) - z) / 2))
    p_prim = P0 * near * 10 ** (-alpha_db * z / 20)
    w = 2 * math.pi * f_audio
    p_up = beta * z * w * P0 ** 2 / (8 * rho * c ** 3)
    p_bk = beta * P0 ** 2 * area * w * w / (16 * math.pi * rho * c ** 4 * alpha * z) * 0.5
    db = lambda p: 20 * math.log10(p / math.sqrt(2) / 20e-6)
    return db(p_prim), db(p_up), db(p_bk), area, a_eff
