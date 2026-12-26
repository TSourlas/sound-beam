#!/usr/bin/env python3
"""Run every audio-chain experiment, write plots to sim/out/ and numbers to sim/out/results.json.

    cd sim && .venv/bin/python run_all.py            # full run (~2-4 min)
    cd sim && .venv/bin/python run_all.py --quick    # fewer points
"""
import json
import math
import sys
import time
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from scipy import signal

sys.path.insert(0, str(Path(__file__).parent))
from beam_sim import params as P, transducer as T, dsp, acoustics as A, analysis as X  # noqa: E402

OUT = Path(__file__).parent / 'out'
OUT.mkdir(exist_ok=True)
QUICK = '--quick' in sys.argv

# reference palette (dataviz skill, light mode), fixed order
C = ['#257de0', '#f47230', '#00b894', '#f2a600', '#ee7fac', '#008a17', '#6a4ce2', '#ec4647']
plt.rcParams.update({
    'figure.dpi': 130, 'savefig.dpi': 130, 'font.size': 9, 'axes.titlesize': 10,
    'axes.edgecolor': '#999999', 'axes.labelcolor': '#191919', 'xtick.color': '#666666',
    'ytick.color': '#666666', 'axes.grid': True, 'grid.color': '#e6e6e6', 'grid.linewidth': 0.6,
    'lines.linewidth': 1.6, 'legend.frameon': False, 'axes.spines.top': False, 'axes.spines.right': False,
})

R = {}
t_start = time.time()


def log(*a):
    print(f'[{time.time() - t_start:6.1f}s]', *a, flush=True)


# ------------------------------------------------------------------ 0. resolution
R['resolution_150MHz'] = X.resolution_numbers(P.P_CYCLES)
R['resolution_300MHz'] = X.resolution_numbers(2 * P.P_CYCLES)
log('resolution', R['resolution_150MHz'])

# ------------------------------------------------------------------ 1. transducer / matching
Lc, L0 = P.l_match_conjugate(), P.l_match_c0()
R['zone_conjugate_L'] = {k: (v if not isinstance(v, complex) else [v.real, v.imag]) for k, v in T.summary(Lc).items()}
R['zone_C0_resonant_L'] = {k: (v if not isinstance(v, complex) else [v.real, v.imag]) for k, v in T.summary(L0).items()}
f = np.linspace(34e3, 46e3, 2000)
fig, ax = plt.subplots(1, 2, figsize=(9, 3.2))
for i, (lab, L) in enumerate(((f'conjugate match, L = {Lc*1e6:.0f} µH', Lc), (f'L resonant with C0, L = {L0*1e6:.0f} µH', L0))):
    hm, hv, zin = T.zone_response(f, L)
    ax[0].plot(f / 1e3, 20 * np.log10(np.abs(hm) / np.abs(T.zone_response(np.array([40e3]), Lc)[0][0])), color=C[i], label=lab)
    ax[1].plot(f / 1e3, np.abs(hv) * 4 * P.VBUS / math.pi / math.sqrt(2), color=C[i], label=lab)
ax[0].set(xlabel='frequency (kHz)', ylabel='motional current (dB re conj. match @ 40 kHz)', title='Zone acoustic drive response', ylim=(-30, 3))
ax[1].axhline(P.TX_VRMS_MAX, color='#666666', lw=0.8, ls='--')
ax[1].text(34.2, P.TX_VRMS_MAX + 0.5, 'transducer limit 20 Vrms', color='#666666', fontsize=8)
ax[1].set(xlabel='frequency (kHz)', ylabel='transducer voltage at θ = π (Vrms)', title=f'Transducer voltage, VBUS = {P.VBUS:.0f} V')
ax[0].legend(fontsize=8)
fig.tight_layout()
fig.savefig(OUT / 'transducer_response.png')
plt.close(fig)
log('transducer', R['zone_conjugate_L'])

# sensitivity to the unknown motional resistance R1: conjugate L vs the board's 343 uH
rows = []
r1_saved = P.TX_R1
for r1 in (500.0, 1000.0, 2000.0, 4000.0):
    P.TX_R1 = r1
    lc = P.l_match_conjugate()
    sc, sb = T.summary(lc), T.summary(P.L_MATCH_BOARD)
    rows.append(dict(R1_ohm=r1, L_conj_uH=lc * 1e6,
                     conj_peak_hz=sc['peak_freq_Hz'], conj_bw3=sc['bw3_Hz'], conj_Vt=sc['Vt_rms_at_full'], conj_P=sc['P_zone_full_W'],
                     board_rel_db=20 * math.log10(sb['H_mot_f0'] / sc['H_mot_f0']), board_peak_hz=sb['peak_freq_Hz'],
                     board_bw3=sb['bw3_Hz'], board_Vt=sb['Vt_rms_at_full'], board_P=sb['P_zone_full_W']))
P.TX_R1 = r1_saved
R['matching_vs_R1'] = rows
log('matching vs R1', rows)

# ------------------------------------------------------------------ 2. composite response + pre-emphasis
freqs = np.geomspace(150, 16000, 18 if QUICK else 34)
freqs = np.round(freqs / 10) * 10
resp_ideal = X.composite_response(freqs, transducer=False)
resp_tx = X.composite_response(freqs, transducer=True)
pe, target, achieved = X.fit_preemphasis(freqs, resp_tx)
R['preemphasis_params'] = dict(zip(['f_ls', 'g_ls', 'q_ls', 'f_pk', 'g_pk', 'q_pk', 'f_hs', 'g_hs', 'q_hs', 'g0_db'], map(float, pe)))
np.save(OUT / 'preemph_params.npy', pe)

# full chain (48 kHz front end, limiter, resampler, modulator) with pre-emphasis, small signal
chain = dsp.Chain(pe_params=pe, bass=False, mode='sram')
resp_pe = []
for f0 in freqs:
    t = np.arange(int(0.7 * P.FS_IN)) / P.FS_IN
    x = 0.05 * np.sin(2 * np.pi * f0 * t)
    m = chain.run(x, limit=False)
    y = X.drive_and_listen(m['E'], True)
    a, _, _ = A.tone_metrics(y, X.FS_OUT, f0, skip_s=0.25)
    resp_pe.append(20 * math.log10(a / 0.05))
resp_pe = np.array(resp_pe)
ref_i = np.argmin(np.abs(freqs - 1000))
band = (freqs >= 1200) & (freqs <= 12000)
R['response'] = dict(
    freqs=freqs.tolist(), ideal_db=resp_ideal.tolist(), transducer_db=resp_tx.tolist(), with_preemph_db=resp_pe.tolist(),
    preemph_ripple_1k2_12k_db=float(resp_pe[band].max() - resp_pe[band].min()),
    with_preemph_1k_db=float(resp_pe[ref_i]),
    transducer_1k_db=float(resp_tx[ref_i]),
    hf_cut_db=float(resp_tx[band].max() - resp_pe[band].max()),
)
ff_i = np.geomspace(freqs[0], freqs[-1], 2000)
rp_i = np.interp(np.log(ff_i), np.log(freqs), resp_pe)
ref = np.median(resp_pe[band])
for dbd in (3, 6, 12):
    ok = np.where(rp_i >= ref - dbd)[0]
    R['response'][f'minus{dbd}dB_lo_hz'] = float(ff_i[ok.min()])
    R['response'][f'minus{dbd}dB_hi_hz'] = float(ff_i[ok.max()])
log('response', {k: v for k, v in R['response'].items() if not isinstance(v, list)})

fig, ax = plt.subplots(figsize=(7.5, 4))
ax.semilogx(freqs, resp_ideal, color=C[0], label='Berktay only (ideal emitter)')
ax.semilogx(freqs, resp_tx, color=C[1], label='with transducer + matching L')
ax.semilogx(freqs, resp_pe, color=C[2], label='with transducer + pre-emphasis (full chain)')
ax.semilogx(freqs, achieved, color=C[6], lw=1.0, ls='--', label='pre-emphasis EQ (fitted)')
ax.set(xlabel='frequency (Hz)', ylabel='on-axis audio level (dB, 0 = ideal SRAM 1 kHz full scale)',
       title='Simulated on-axis frequency response (SRAM, small signal, PIO-quantised drive)', ylim=(-60, 40))
ax.legend(fontsize=8, loc='lower right')
fig.tight_layout()
fig.savefig(OUT / 'frequency_response.png')
plt.close(fig)

# pre-emphasis at 40 kHz for the modulator-level studies (same analog shelves)
pe40 = dsp.preemph_sos(pe, P.FS_MOD)

# ------------------------------------------------------------------ 3. THD vs level
levels = np.geomspace(0.03, 1.0, 7 if QUICK else 12)
modes = [('DSB-AM (m = 0.8)', 'dsb', None), ('SRAM, fixed carrier', 'sram', None),
         ('SRAM, adaptive carrier k = 1.05', 'sram_adaptive', 1.05),
         ('SRAM, adaptive carrier k = 2', 'sram_adaptive', 2.0), ('SSB (polar, phase used)', 'ssb', None)]
R['thd'] = {}
fig, axs = plt.subplots(1, 3, figsize=(12, 3.6), sharey=True)
for j, f0 in enumerate((400.0, 1000.0, 3000.0)):
    res = X.thd_vs_level(f0, levels, modes)
    R['thd'][f'{f0:.0f}Hz'] = {k: {'level_db': v[:, 0].tolist(), 'thd': v[:, 1].tolist(), 'thdn': v[:, 2].tolist()} for k, v in res.items()}
    for i, (name, _, _) in enumerate(modes):
        v = res[name]
        axs[j].semilogy(20 * np.log10(levels), 100 * v[:, 1], color=C[i], marker='o', ms=3, label=name)
    axs[j].axhline(10, color='#666666', lw=0.8, ls='--')
    axs[j].set(title=f'{f0:.0f} Hz tone', xlabel='programme level (dB re 100 % modulation)')
    log('thd', f0)
axs[0].set_ylabel('THD (%)')
axs[0].legend(fontsize=7, loc='upper left')
fig.suptitle('THD vs level through the transducer model (no pre-emphasis; Berktay demodulation)', fontsize=10)
fig.tight_layout()
fig.savefig(OUT / 'thd_vs_level.png')
plt.close(fig)

# ------------------------------------------------------------------ 4. multitone (music-like), with pre-emphasis
mt_levels_db = np.array([-18, -12, -9, -6, -3, 0]) if not QUICK else np.array([-12, -6, 0])
mt_modes = [('SRAM, fixed carrier', 'sram', None), ('SRAM adaptive k = 1.05', 'sram_adaptive', 1.05),
            ('SRAM adaptive k = 1.5', 'sram_adaptive', 1.5), ('SRAM adaptive k = 2', 'sram_adaptive', 2.0),
            ('SRAM adaptive k = 3', 'sram_adaptive', 3.0), ('SSB (polar)', 'ssb', None), ('DSB-AM (m = 0.8)', 'dsb', None)]
base = X.multitone(pe_sos40=pe40)
R['multitone'] = {}
fig, ax = plt.subplots(1, 2, figsize=(10, 3.8))
for i, (name, mode, k) in enumerate(mt_modes):
    dist, lvl, car = [], [], []
    for ldb in mt_levels_db:
        s = base * 10 ** (ldb / 20)
        E = X.envelope_for(s, mode, k)
        y = X.drive_and_listen(E, True)
        d, l = X.multitone_distortion(y)
        dist.append(d)
        lvl.append(l)
        car.append(X.carrier_rms_db(E))
    R['multitone'][name] = dict(level_db=mt_levels_db.tolist(), distortion_db=dist, out_db=lvl, carrier_rms_db=car)
    ax[0].plot(mt_levels_db, dist, color=C[i], marker='o', ms=3, label=name)
    ax[1].plot(mt_levels_db, car, color=C[i], marker='o', ms=3, label=name)
    log('multitone', name, [round(d, 1) for d in dist])
ax[0].axhline(-20, color='#666666', lw=0.8, ls='--')
ax[0].set(xlabel='programme peak level (dB re 100 % modulation)', ylabel='distortion + IMD re tones (dB)',
          title='Music-like 10-tone signal, pre-emphasised')
ax[1].set(xlabel='programme peak level (dB re 100 % modulation)', ylabel='ultrasound rms (dB re full carrier)',
          title='Carrier (exposure, power) for the same signals')
ax[0].legend(fontsize=7)
fig.tight_layout()
fig.savefig(OUT / 'multitone_distortion.png')
plt.close(fig)

# ------------------------------------------------------------------ 5. psychoacoustic bass
t = np.arange(int(1.0 * P.FS_IN)) / P.FS_IN
xb = 0.25 * np.sin(2 * np.pi * 80 * t) + 0.25 * np.sin(2 * np.pi * 110 * t) + 0.1 * np.sin(2 * np.pi * 1000 * t)
spec = {}
for lab, bass in (('without', False), ('with', True)):
    ch = dsp.Chain(pe_params=pe, bass=bass, mode='sram')
    m = ch.run(xb, limit=True)
    y = X.drive_and_listen(m['E'], True)
    seg = y[int(0.4 * X.FS_OUT):]
    w = signal.windows.blackmanharris(len(seg))
    Y = 20 * np.log10(np.abs(np.fft.rfft(seg * w)) / (w.sum() / 2) + 1e-9)
    ff = np.fft.rfftfreq(len(seg), 1 / X.FS_OUT)
    spec[lab] = (ff, Y)
ff = spec['with'][0]
cue = (ff > 200) & (ff < 1200) & (np.abs(ff - 1000) > 20)
p_with = 10 * np.log10(np.sum(10 ** (spec['with'][1][cue] / 10)))
p_without = 10 * np.log10(np.sum(10 ** (spec['without'][1][cue] / 10)))
ref1k = spec['with'][1][np.argmin(np.abs(ff - 1000))]
R['bass'] = dict(harmonic_cue_gain_db=float(p_with - p_without), cue_re_1k_tone_db=float(p_with - ref1k))
fig, ax = plt.subplots(figsize=(7.5, 3.4))
for i, lab in enumerate(('without', 'with')):
    ax.plot(spec[lab][0], spec[lab][1], color=C[i], lw=1.0, label=f'{lab} psychoacoustic bass')
ax.set(xlim=(40, 1500), ylim=(-90, 10), xlabel='frequency (Hz)', ylabel='level (dB)',
       title='80 + 110 Hz (inaudible from the array) + 1 kHz reference: harmonic cues 240-1200 Hz')
ax.legend(fontsize=8)
fig.tight_layout()
fig.savefig(OUT / 'psychoacoustic_bass.png')
plt.close(fig)
log('bass', R['bass'])

# ------------------------------------------------------------------ 6. drive spectrum (exact PIO waveform)
nfr = 400 if QUICK else 2000
tt = np.arange(nfr) / P.FS_MOD
s = 0.5 * np.sin(2 * np.pi * 1000 * tt)
E = X.envelope_for(s, 'sram')
th = dsp.theta_cycles(np.outer(P.APOD, E))[0]
wv = A.drive_waveform(th).astype(np.float32) * P.VBUS
n = len(wv)
win = signal.windows.blackmanharris(n).astype(np.float32)
Y = np.abs(np.fft.rfft(wv * win)) / (win.sum() / 2)
fr = np.fft.rfftfreq(n, 1 / P.SYS_CLK_HZ)
sel = fr < 200e3
Ydb = 20 * np.log10(Y[sel] + 1e-9)
fr = fr[sel]
i40 = np.argmin(np.abs(fr - 40e3))
R['drive_spectrum'] = dict(carrier_dbV=float(Ydb[i40]),
                           third_harmonic_dbc=float(Ydb[np.argmin(np.abs(fr - 120e3))] - Ydb[i40]),
                           floor_dbc_30_50k=float(np.median(Ydb[(fr > 30e3) & (fr < 50e3)]) - Ydb[i40]))
fig, ax = plt.subplots(figsize=(7.5, 3.4))
ax.plot(fr / 1e3, Ydb, color=C[0], lw=0.8)
ax.set(xlabel='frequency (kHz)', ylabel='zone differential voltage (dBV)', ylim=(Ydb.max() - 110, Ydb.max() + 5),
       title=f'Spectrum of the PIO phase-shift drive (exact edges @ {P.SYS_CLK_HZ/1e6:.0f} MHz), 1 kHz tone, SRAM')
fig.tight_layout()
fig.savefig(OUT / 'drive_spectrum.png')
plt.close(fig)
log('drive spectrum', R['drive_spectrum'])

# ------------------------------------------------------------------ 7. quantisation
q = X.quantisation_study()
R['quantisation_thdn_1k'] = q
log('quantisation', q)

# ------------------------------------------------------------------ 8. clock drift
fig, ax = plt.subplots(1, 2, figsize=(10, 3.2))
R['drift'] = {}
for i, ppm in enumerate((+100.0, -100.0, +20.0)):
    tq, fill, eps = X.drift_loop(ppm, dur_s=30 if QUICK else 60)
    ax[0].plot(tq, fill, color=C[i], label=f'{ppm:+.0f} ppm')
    ax[1].plot(tq, eps * 1e6, color=C[i], label=f'{ppm:+.0f} ppm')
    last = eps[len(eps) // 2:]
    R['drift'][f'{ppm:+.0f}ppm'] = dict(fill_min=float(fill.min()), fill_max=float(fill.max()),
                                        settle_eps_ppm=float(np.mean(last) * 1e6), eps_pp_ppm=float((last.max() - last.min()) * 1e6))
ax[0].set(xlabel='time (s)', ylabel='input FIFO fill (samples)', title='Adaptive resampler: FIFO fill (target 384)')
ax[1].set(xlabel='time (s)', ylabel='ratio correction (ppm)', title='Ratio correction ε')
ax[0].legend(fontsize=8)
fig.tight_layout()
fig.savefig(OUT / 'clock_drift.png')
plt.close(fig)
log('drift', R['drift'])

# ------------------------------------------------------------------ 9. beam pattern / apodization
pts, zone = X.array_geometry()
counts = np.bincount(zone, minlength=P.N_ZONES)
R['array'] = dict(elements=int(len(pts)), per_zone=counts.tolist())
fig, ax = plt.subplots(1, 2, figsize=(10, 3.6))
R['beam'] = {}
for i, (lab, wz) in enumerate((('uniform', np.ones(P.N_ZONES)), ('apodized ' + str(P.APOD), np.array(P.APOD)))):
    w = wz[zone]
    ang, pat = X.beam_pattern(pts, w)
    bw, sll = X.lobe_stats(ang, pat)
    bw2, sll2 = X.lobe_stats(ang, pat ** 2)
    R['beam'][lab] = dict(bw3_40k_deg=float(bw), sll_40k_db=float(sll), bw3_audio_proxy_deg=float(bw2), sll_audio_proxy_db=float(sll2),
                          spot_2m_m=float(2 * 2.0 * math.tan(math.radians(bw2 / 2))),
                          rel_on_axis_db=float(20 * np.log10(np.sum(w) / len(w))))
    ax[0].plot(ang, 20 * np.log10(pat / pat.max()), color=C[i], lw=1.0, label=lab)
    ax[1].plot(ang, 40 * np.log10(pat / pat.max()), color=C[i], lw=1.0, label=lab)
for a_, ttl in ((ax[0], '40 kHz primary (horizontal cut)'), (ax[1], 'audio proxy = primary² (Westervelt product)')):
    a_.set(xlim=(-60, 60), ylim=(-60, 2), xlabel='angle (deg)', ylabel='dB', title=ttl)
for j, fm in enumerate((-0.6, -0.3)):
    ph = X.defocus_phases(pts, zone, fm)
    ang, pat = X.beam_pattern_phased(pts, zone, P.APOD, ph)
    bw, sll = X.lobe_stats(ang, pat)
    w0 = np.array(P.APOD)[zone]
    onaxis = float(20 * np.log10(pat[np.argmin(np.abs(ang))] * 1.0))
    R['beam'][f'apodized + defocus f={fm} m'] = dict(bw3_40k_deg=float(bw), sll_40k_db=float(sll),
                                                    zone_phase_deg=np.degrees(ph).round(1).tolist(), on_axis_db_re_apod=onaxis)
    ax[0].plot(ang, 20 * np.log10(pat / pat.max()), color=C[2 + j], lw=1.0, label=f'apodized + defocus f = {fm} m')
ax[0].legend(fontsize=7)
fig.tight_layout()
fig.savefig(OUT / 'beam_pattern.png')
plt.close(fig)
log('beam', R['beam'], R['array'])

# ------------------------------------------------------------------ 10. levels / exposure
# Surface level from a typical 16 mm Tx spec: 115 dB @ 0.3 m, 10 Vrms -> piston far-field back-projection
k = 2 * math.pi * P.F_CARRIER / 343.0
a_el = 0.008
ps_10v = P.TX_SPL_10V_30CM + 20 * math.log10(2 * 0.3 / (k * a_el ** 2))
vt_full = R['zone_conjugate_L']['Vt_rms_at_full']
ps_full = ps_10v + 20 * math.log10(vt_full / 10.0)
rows = []
for drop in (0, 6, 12, 18, 24):
    prim, up, bk, area, a_eff = X.level_estimate(ps_full - drop, z=2.0)
    rows.append(dict(drive_db=-drop, primary_at_2m_db=prim, audio_1k_upper_db=up, audio_1k_berktay_db=bk))
R['levels'] = dict(surface_db_at_10Vrms=ps_10v, surface_db_full=ps_full, array_area_m2=area, rows=rows,
                   rayleigh_m=k * a_eff ** 2 / 2)
log('levels', R['levels'])

(OUT / 'results.json').write_text(json.dumps(R, indent=1, default=float))
log('done ->', OUT)
