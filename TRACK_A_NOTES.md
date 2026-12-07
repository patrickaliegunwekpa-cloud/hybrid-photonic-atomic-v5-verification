# Plain-Language Overview

Track A provides the Logic Gate Control and Readout Software for the v5.0 Hybrid Photonic-Atomic Quantum Processor test-coupon layout v0.7.2 (3400 x 2200 um).

`logic_gate_controller.py` simulates and controls the v5.0 gate/readout model aligned with `dual_rod_logic_readout_v0_7_2.gds` and `dual_rod_v0_7_2.lyp`. It:

- calibrates baseline loss and detector offset using `LOOPBACK_1` and `LOOPBACK_2`;
- reads and logs `RO_1` through `RO_4`;
- models routing across the 9x9 white-light grid;
- models the dual-rod stages: PPLN subtractive behavior and `(111)-GaP` mixing behavior;
- runs nominal, fabrication bias, coupling drift, stress, and all-preset sweeps;
- validates JSON and CSV logs with `validate_run_log()`; and
- packages deliverables through `bundle_emergent_v0_7_2.py` or `update_project_bundle()`.

Track A is currently **simulation-only**. It is not wired to physical lab instruments or DAQ hardware.

# Pad, Loopback & Architecture Map

The 10 top-bank pads are:

1. `CLK_IN`
2. `CTRL_A`
3. `CTRL_B`
4. `RO_1`
5. `RO_2`
6. `RO_3`
7. `RO_4`
8. `TRIG`
9. `BIAS`
10. `GND`

The loopback and optical architecture are:

- `LOOPBACK_1` and `LOOPBACK_2`: calibration channels used to estimate baseline transmission and detector offset.
- 9x9 white-light grid: routes the simulated optical inputs across the test-coupon readout model.
- PPLN block: subtractive logic behavior, driven strongly by `CTRL_A` and affected by `BIAS`, clock state, grid routing, and tolerances.
- `(111)-GaP` block: mixing behavior, driven strongly by `CTRL_B` and affected by `CTRL_A`, `BIAS`, clock state, grid routing, and tolerances.
- `RO_1` and `RO_2`: primary PPLN/subtractive response channels.
- `RO_3` and `RO_4`: primary GaP/mixing response channels.

# How Anyone Uses This Script & Bundle

Run the controller from the project directory:

```text
python logic_gate_controller.py
python logic_gate_controller.py --validate
python logic_gate_controller.py --sweep nominal
python logic_gate_controller.py --sweep fabrication_bias
python logic_gate_controller.py --sweep coupling_drift
python logic_gate_controller.py --sweep stress
python logic_gate_controller.py --sweep all
python logic_gate_controller.py --validate <log_path>
python logic_gate_controller.py --bundle
```

- `--validate`: validates a JSON or CSV log and prints a pass/warn summary for controls, loopbacks, and readouts.
- `--sweep <preset>`: runs the truth table repeatedly across the preset's bias, coupling, and noise tolerance values.
- `--bundle`: refreshes `dual_rod_logic_readout_v0_7_2_bundle.zip`.
- JSON and CSV demo/sweep results are stored in `readout_runs`.
- Reviewers can open CSV files in Excel or a text editor and JSON files in VS Code or another JSON viewer.
- Combine sweep results to test bias and coupling-drift margins before locking parameters.
- A future physical instrument or DAQ can implement `HardwareBackend` or replace `SimulatedBackend` while preserving `LogicGateController`, channel names, calibration routines, and output formats.

# Current Status & Next Direction

Track A core control, loopback calibration, readout logging, truth-table sweeps, validation, and bundling are wrapped and ready inside:

the project folder containing this file

Keep `TRACK_A_NOTES.md` and `dual_rod_logic_readout_v0_7_2_bundle.zip` synchronized whenever scripts or layouts change. When the Track A direction is accepted, the next step is to move to Track B / Emergent Ventures, then later connect a real driver behind `HardwareBackend` only after lab hardware and safety requirements are defined.
