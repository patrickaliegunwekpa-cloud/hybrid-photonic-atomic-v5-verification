# Hybrid Photonic-Atomic Quantum Processor v5.0
## Dual-Rod Logic & Readout Verification Suite

This portable release contains the v0.7.2 dual-rod test-coupon layout and a
simulation-only control, sweep, and validation runner. No physical lab
instrument or DAQ is accessed.

## Architecture

The test coupon has a **3400 x 2200 um** die frame. Its modeled signal path
covers a 9x9 broadband white-light grid feeding a PPLN subtractive rod and a
(111)-GaP mixing rod. `LOOPBACK_1` and `LOOPBACK_2` calibrate baseline
transmission and detector offset; `RO_1` through `RO_4` report the modeled
readouts.

The layout is provided as `dual_rod_logic_readout_v0_7_2.gds`, with layer
styling in `dual_rod_v0_7_2.lyp`. The Python controller is an illustrative,
deterministic software model—not a foundry-qualified design or measured device.

## Verification

The complete local run passed all four sweep presets:

| Preset | Configurations | Truth-table records |
|---|---:|---:|
| `nominal` | 1 | 4 |
| `fabrication_bias` | 5 | 20 |
| `coupling_drift` | 5 | 20 |
| `stress` | 8 | 32 |

Overall: **PASS** — 19 truth-table scenarios, 57 gate-response checks, 304
readout checks, and 152 loopback checks passed.

![v5.0 Simulation Benchmarks](v5_main_simulation_chart.png)

Detailed results are in `V5_SIMULATION_BENCHMARKS.md` and
`v5_simulation_summary.json`.

## Quickstart

Use Python 3.10 or newer:

```bash
python -m pip install -r requirements.txt
python run_v5_main_simulation.py
```

The runner reads the GDS in this directory, writes benchmark outputs beside
the scripts, and creates per-preset JSON/CSV logs in `readout_runs/`.

## Repository contents

- `run_v5_main_simulation.py` — main preset runner and benchmark generator.
- `logic_gate_controller.py` — control, simulation, sweep, and log helpers.
- `dual_rod_logic_readout_v0_7_2.gds` — coupon layout.
- `dual_rod_v0_7_2.lyp` — KLayout layer properties.
- `V5_SIMULATION_BENCHMARKS.md`, `v5_simulation_summary.json` — run results.
- `v5_main_simulation_chart.png` — nominal/stress channel margin plot.
- `TRACK_A_NOTES.md` — plain-language software and architecture notes.
- `requirements.txt` — minimal runtime dependencies.
