# v5.0 Main-Layer Simulation Benchmarks

Generated: 2026-12-07T16:51:29+00:00

## Scope and model boundary

This is a deterministic software simulation using the local
`logic_gate_controller.py` model. It is not a measurement and does not connect
to laboratory instruments. The model covers the 9x9 broadband routing matrix,
PPLN subtractive response, (111)-GaP mixing response, loopback calibration,
and four readout channels.

## Layout check

- GDS: `dual_rod_logic_readout_v0_7_2.gds`
- Die-frame bounds: `[0.0, 0.0, 3400.0, 2200.0]` um
- Die-frame size: `3400.0 x 2200.0` um
- Requested die-frame size: `3400 x 2200` um
- Die-frame size check: **PASS**
- Full GDS hierarchy bounds including layout annotations: `[-31.0, -222.6, 4480.0, 2200.0]` um
- Full hierarchy extent: `4511.0 x 2422.6` um
- Flattened polygons: 6396
- Polygon counts by required layer: `{'1': 408, '2': 1374, '3': 161, '4': 1367, '5': 1349, '10': 1736}`
- All required layers present: **PASS**

## Sweep results

| Preset | Configurations | Records | Log validation |
|---|---:|---:|---|
| `nominal` | 1 | 4 | PASS |
| `fabrication_bias` | 5 | 20 | PASS |
| `coupling_drift` | 5 | 20 | PASS |
| `stress` | 8 | 32 | PASS |

- Truth-table scenarios passed: 19 / 19
- Gate-direction checks passed: 57 / 57
- Readout values checked: 304
- Loopback values checked: 152
- Maximum calibrated loopback residuals from 0.90 / 0.60 reference: `{'LOOPBACK_1': 0.031092525239444724, 'LOOPBACK_2': 0.046846708142930904}`

## Calibrated channel margins

Margin is the distance to the nearest normalized rail, `min(value, 1 − value)`,
with valid normalized values in `[0, 1]`. The reported margin is the worst
(smallest) margin across all truth-table states in each preset.

| Channel | Nominal worst-case rail margin | Stress worst-case rail margin |
|---|---:|---:|
| RO_1 | 0.3998 | 0.3815 |
| RO_2 | 0.4808 | 0.4510 |
| RO_3 | 0.4256 | 0.3903 |
| RO_4 | 0.4692 | 0.4363 |
| LOOPBACK_1 | 0.0962 | 0.0824 |
| LOOPBACK_2 | 0.3986 | 0.3608 |

## Worst-case stress deltas versus nominal

For each channel, the table reports the stress record with the largest absolute
shift from the nominal record at the same truth-table step.

| Channel | Worst stress − nominal delta | Absolute shift | Step | Bias tolerance | Coupling drift |
|---|---:|---:|---|---:|---:|
| RO_1 | +0.0543 | 0.0543 | PPLN_SUBTRACT_10 | -0.100 V | +0.100 |
| RO_2 | +0.0389 | 0.0389 | COMBINED_11 | -0.100 V | +0.100 |
| RO_3 | +0.0352 | 0.0352 | COMBINED_11 | -0.100 V | +0.100 |
| RO_4 | +0.0351 | 0.0351 | COMBINED_11 | -0.100 V | +0.100 |
| LOOPBACK_1 | -0.0318 | 0.0318 | IDLE_00 | -0.100 V | -0.100 |
| LOOPBACK_2 | -0.0482 | 0.0482 | COMBINED_11 | +0.100 V | +0.100 |

## Issues

- None.

## Output files

- `v5_simulation_summary.json`
- `V5_SIMULATION_BENCHMARKS.md`
- `v5_main_simulation_chart.png`
- Per-preset JSON/CSV run logs in `readout_runs`
