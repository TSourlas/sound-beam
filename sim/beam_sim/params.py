"""Single source of numeric parameters for the Beam audio chain.

The C firmware gets the same numbers through fw/common/dsp/beam_dsp_coeffs.h, which
sim/gen_vectors.py generates from this file. Change values here, regenerate, re-test.
"""
import math

# ---------------------------------------------------------------- clocks / PIO
SYS_CLK_HZ = 150_000_000          # RP2350 nominal; no overclock needed
F_CARRIER = 40_000.0               # Hz
P_CYCLES = int(round(SYS_CLK_HZ / F_CARRIER))   # 3750 sysclk per carrier period
HALF_P = P_CYCLES // 2             # 1875
PIO_LOOP_OVERHEAD = 2              # cycles per half period not in the jmp loop (out + first jmp)

# ---------------------------------------------------------------- sample rates
FS_IN = 48_000                     # I2S from the ESP32 (44.1k also supported)
FS_MOD = F_CARRIER                 # one envelope value per carrier cycle

# ---------------------------------------------------------------- input stage (at FS_IN)
HPF_HZ = 250.0                     # 4th-order Butterworth main-path high-pass
BASS_BP_LO_HZ = 50.0               # psychoacoustic bass: band of the missing fundamentals
BASS_BP_HI_HZ = 250.0
BASS_ENV_ATT_S = 0.005
BASS_ENV_REL_S = 0.100
BASS_H = (0.55, 0.35, 0.20)        # Chebyshev weights for 2nd, 3rd, 4th harmonic
BASS_OUT_HP_HZ = 250.0             # keep only reproducible harmonics
BASS_OUT_LP_HZ = 1200.0
BASS_GAIN = 1.0

PREEMPH_MAX_BOOST_DB = 18.0        # headroom cap for the pre-emphasis at low frequencies
PREEMPH_FIT_LO_HZ = 300.0
PREEMPH_FIT_HI_HZ = 12_000.0

LIM_LOOKAHEAD = 48                 # samples at FS_IN (1 ms)
LIM_THRESH = 0.97                  # peak target (full scale = 1.0 = 100 % SRAM modulation)
LIM_ATT_S = 0.0002                 # 1/5 of the lookahead -> gain settled (>99 %) before the peak
LIM_REL_S = 0.080

# ---------------------------------------------------------------- resampler
RS_TAPS = 32
RS_PHASES = 128
RS_CUTOFF_HZ = 16_000.0
RS_KAISER_BETA = 7.0

# ---------------------------------------------------------------- modulator (at FS_MOD)
MOD_LOOKAHEAD = 200                # 5 ms hold window ahead of the delayed audio
CAR_ATT_S = 0.001                  # 5 tau inside the 5 ms lookahead -> settled before the peak
CAR_REL_S = 0.300
CAR_MARGIN = 2.0                   # c >= 2|s|: modulation depth <= 50 % (THD ~8 %, see results)
CAR_FLOOR = 0.02                   # c floor -> carrier amplitude sqrt(0.01)=0.1 (-20 dB) while idle
DSB_M = 0.8                        # modulation index used for the DSB-AM comparison
SILENCE_DBFS = -70.0
SILENCE_HOLD_S = 1.0
FADE_OUT_S = 0.200
FADE_IN_S = 0.020

# ---------------------------------------------------------------- zones / apodization
N_ZONES = 4
APOD = (1.00, 0.90, 0.70, 0.45)    # amplitude weight per zone (1 = innermost)
ZONE_PHASE_TRIM_CYCLES = (0, 0, 0, 0)

# ---------------------------------------------------------------- transducer + matching (per element)
# Butterworth-Van Dyke model. C0, SPL and max drive from the HY40A16T12-1 datasheet
# Qm and R1 are estimates -> measure one zone's impedance.
TX_C0 = 2.2e-9
TX_QM = 25.0
TX_R1 = 1000.0
TX_F0 = 40_000.0
ELEMENTS_PER_ZONE = 21            # 84 elements, 4 x 21
R_SOURCE = 0.7 + 0.5               # DRV8876 HS+LS R_DS(on) + inductor DCR
VBUS = 20.0
TX_VRMS_MAX = 49.0                 # datasheet: 140 Vpp max drive
TX_SPL_10V_30CM = 116.0            # datasheet: >= 116 dB at 10 Vrms, 30 cm
L_MATCH_BOARD = 343e-6             # value chosen on the array/MAIN boards (resonant with C0)


def bvd_zone():
    """Per-zone BVD parameters (N elements in parallel)."""
    n = ELEMENTS_PER_ZONE
    w0 = 2 * math.pi * TX_F0
    L1 = TX_QM * TX_R1 / w0
    C1 = 1.0 / (w0 * w0 * L1)
    return dict(C0=TX_C0 * n, R1=TX_R1 / n, L1=L1 / n, C1=C1 * n)


def l_match_conjugate():
    """Series L that cancels the zone's reactance at f0 (conjugate match)."""
    z = bvd_zone()
    w0 = 2 * math.pi * TX_F0
    zt = 1.0 / (1j * w0 * z['C0'] + 1.0 / z['R1'])
    return -zt.imag / w0


def l_match_c0():
    """Series L that resonates with C0 alone (the architecture's first guess)."""
    w0 = 2 * math.pi * TX_F0
    return 1.0 / (w0 * w0 * bvd_zone()['C0'])
