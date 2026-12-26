# Beam audio-chain simulation

Python model of the parametric-array audio chain, used to choose the modulation and
DSP parameters and to generate reference vectors for the C DSP in `fw/common/dsp`.

```sh
cd sim
/usr/bin/python3 -m venv .venv            # Apple Python 3.9; Homebrew 3.15 had a broken pip/pyexpat
.venv/bin/pip install -r requirements.txt
.venv/bin/python run_all.py               # full run, ~3 min -> out/*.png, out/results.json
.venv/bin/python run_all.py --quick       # fewer points
.venv/bin/python gen_vectors.py           # reference vectors for fw/host_test
```

| module | what it models |
|---|---|
| `beam_sim/params.py` | every constant (sample rates, carrier, PIO clock, transducer BVD, matching L, apodization, DSP tunings); single source of truth, mirrored in `fw/common/dsp/beam_dsp_types.h` |
| `beam_sim/transducer.py` | per-zone Butterworth-Van Dyke model + series matching inductor + DRV8876 source resistance; voltage at the element, motional (pressure) response |
| `beam_sim/dsp.py` | front end (HPF, psychoacoustic bass, cut-only pre-emphasis, look-ahead limiter), polyphase resampler + PI drift loop, DSB / SRAM / SRAM + adaptive-carrier modulators, joint zone rounding of the PIO phase (theta), PIO word generator |
| `beam_sim/acoustics.py` | Berktay far-field demodulation (p ~ d²/dt² E²), absorption, on-axis summation of the zones, beam pattern of the 4-zone array |
| `beam_sim/analysis.py` | THD / THD+N, multitone distortion, frequency-response sweeps, PIO resolution, matching studies |
| `run_all.py` | runs everything, writes plots and `out/results.json` |
| `gen_vectors.py` | writes `fw/host_test/vectors/*.bin` (the C tests compare against these) |

Outputs (`out/`): `frequency_response.png`, `thd_vs_level.png`, `multitone_distortion.png`,
`drive_spectrum.png`, `transducer_response.png`, `psychoacoustic_bass.png`, `beam_pattern.png`,
`clock_drift.png`, `results.json`.

Limits of the model: Berktay is a far-field, quasi-linear approximation (no shock, no
near-field), the transducer is a single-mode BVD with estimated Qm/R1 (measure one zone's
impedance and update `TX_R1`/`TX_QM`), and absolute SPL is calibrated only through the
datasheet's 116 dB @ 10 Vrms / 30 cm. Use it for relative decisions (modulation, filters,
resolution), not for absolute loudness promises.
