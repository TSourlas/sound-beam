"""Zone electrical + electro-acoustic model: bridge -> R_s -> series L -> BVD transducer zone.

Radiated pressure is taken proportional to the motional (velocity) current. Over 36-44 kHz the
omega factor of piston radiation changes the response by < 1 dB and is ignored.
"""
import numpy as np
from . import params as P


def zone_response(f, l_match, r_s=None, zone=None):
    """Return (H_motional, H_vt, Z_in) for drive-voltage input at frequencies f (Hz, array).

    H_motional = i_motional / v_drive  [A/V]
    H_vt       = v_transducer / v_drive
    """
    if r_s is None:
        r_s = P.R_SOURCE
    z = zone or P.bvd_zone()
    s = 2j * np.pi * np.asarray(f, dtype=float)
    s = np.where(s == 0, 1e-9j, s)
    z_mot = z['R1'] + s * z['L1'] + 1.0 / (s * z['C1'])
    z_c0 = 1.0 / (s * z['C0'])
    z_t = 1.0 / (1.0 / z_mot + 1.0 / z_c0)
    z_in = r_s + s * l_match + z_t
    i_in = 1.0 / z_in
    v_t = i_in * z_t
    i_mot = v_t / z_mot
    return i_mot, v_t, z_in


def baseband_filter(n, fs_bb, l_match, normalize=True):
    """Frequency response of the zone for a complex envelope sampled at fs_bb, length-n FFT grid.

    The envelope's spectral line at df maps to the real frequency f0 + df; negative real
    frequencies use the Hermitian image.
    """
    df = np.fft.fftfreq(n, 1.0 / fs_bb)
    f = P.TX_F0 + df
    h, _, _ = zone_response(np.abs(f), l_match)
    h = np.where(f < 0, np.conj(h), h)
    if normalize:
        h0, _, _ = zone_response(np.array([P.TX_F0]), l_match)
        h = h / h0[0]
    return h


def summary(l_match):
    """Key electrical numbers of one zone at f0 and its -3 dB envelope bandwidth."""
    f = np.linspace(30e3, 50e3, 20001)
    hm, hv, zin = zone_response(f, l_match)
    i0 = np.argmin(np.abs(f - P.TX_F0))
    mag = np.abs(hm)
    pk = mag.max()
    band = f[mag >= pk / np.sqrt(2)]
    # fundamental of the differential bridge voltage at theta = pi: 4*VBUS/pi peak
    v_drive_rms_max = 4 * P.VBUS / np.pi / np.sqrt(2)
    vt_rms = abs(hv[i0]) * v_drive_rms_max
    p_in = v_drive_rms_max ** 2 * (1.0 / zin[i0]).real
    return dict(
        L_uH=l_match * 1e6,
        Zin_ohm=complex(zin[i0]),
        Vt_over_Vdrive=float(abs(hv[i0])),
        Vt_rms_at_full=float(vt_rms),
        P_zone_full_W=float(p_in),
        peak_freq_Hz=float(f[np.argmax(mag)]),
        bw3_Hz=float(band.max() - band.min()),
        H_mot_f0=float(mag[i0]),
        theta_cap_frac=float(min(1.0, P.TX_VRMS_MAX / vt_rms)),
    )
