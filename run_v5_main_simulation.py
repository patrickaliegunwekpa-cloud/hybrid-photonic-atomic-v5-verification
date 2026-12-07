"""Run the v5.0 coupon truth table and tolerance benchmarks.

This is a software-only model. It reads the local GDS for geometry checks and
uses the local logic_gate_controller simulation; it does not access hardware.
"""

from __future__ import annotations

import json
import math
import time
from collections import defaultdict
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

import gdstk
import matplotlib

matplotlib.use("Agg")

import matplotlib.pyplot as plt
import numpy as np

from logic_gate_controller import (
    PinConfig,
    SimulationConfig,
    run_sweep,
    sweep_presets,
    validate_run_log,
)


ROOT = Path(__file__).resolve().parent
GDS_PATH = ROOT / "dual_rod_logic_readout_v0_7_2.gds"
READOUT_DIR = ROOT / "readout_runs"
REPORT_PATH = ROOT / "V5_SIMULATION_BENCHMARKS.md"
SUMMARY_PATH = ROOT / "v5_simulation_summary.json"
CHART_PATH = ROOT / "v5_main_simulation_chart.png"
TARGET_DIE_SIZE_UM = (3400.0, 2200.0)
PRESET_NAMES = ("nominal", "fabrication_bias", "coupling_drift", "stress")
EXPECTED_STEPS = {
    "IDLE_00",
    "GAP_MIX_01",
    "PPLN_SUBTRACT_10",
    "COMBINED_11",
}
READOUT_CHANNELS = ("RO_1", "RO_2", "RO_3", "RO_4")
LOOPBACK_CHANNELS = (
    ("LOOPBACK_1", "loopback_1_calibrated", 0.9),
    ("LOOPBACK_2", "loopback_2_calibrated", 0.6),
)


def _inspect_layout(path: Path) -> dict[str, Any]:
    if not path.is_file():
        raise FileNotFoundError(f"Required coupon GDS is missing: {path}")

    library = gdstk.read_gds(path)
    if not library.cells:
        raise ValueError(f"GDS contains no cells: {path}")
    context_cells = [cell for cell in library.cells if cell.name == "$$$CONTEXT_INFO$$$"]
    cell = context_cells[0] if context_cells else library.top_level()[0]
    polygons = cell.get_polygons(apply_repetitions=True)
    if not polygons:
        raise ValueError("GDS top-level hierarchy contains no polygons.")

    layer_counts: dict[str, int] = {}
    for layer in (1, 2, 3, 4, 5, 10):
        layer_counts[str(layer)] = sum(
            polygon.layer == layer and polygon.datatype == 0
            for polygon in polygons
        )
    missing_layers = [
        layer for layer, count in layer_counts.items() if count == 0
    ]

    bounds = cell.bounding_box()
    if bounds is None:
        raise ValueError("GDS geometry has no measurable bounds.")
    (gds_x_min, gds_y_min), (gds_x_max, gds_y_max) = bounds

    frame_candidates = []
    for polygon in polygons:
        if polygon.layer != 10 or polygon.datatype != 0:
            continue
        polygon_bounds = polygon.bounding_box()
        (x_min, y_min), (x_max, y_max) = polygon_bounds
        if x_max - x_min >= TARGET_DIE_SIZE_UM[0] * 0.9:
            frame_candidates.append(polygon_bounds)
    if not frame_candidates:
        raise ValueError("Could not locate the full-width die-frame geometry on layer 10/0.")

    frame_bounds = (
        min(bounds[0][0] for bounds in frame_candidates),
        min(bounds[0][1] for bounds in frame_candidates),
        max(bounds[1][0] for bounds in frame_candidates),
        max(bounds[1][1] for bounds in frame_candidates),
    )
    frame_width = frame_bounds[2] - frame_bounds[0]
    frame_height = frame_bounds[3] - frame_bounds[1]
    dimension_match = (
        math.isclose(frame_width, TARGET_DIE_SIZE_UM[0], abs_tol=0.01)
        and math.isclose(frame_height, TARGET_DIE_SIZE_UM[1], abs_tol=0.01)
    )
    return {
        "path": path.name,
        "top_cell": cell.name,
        "die_frame_bounds_um": list(frame_bounds),
        "die_frame_size_um": [frame_width, frame_height],
        "target_die_size_um": list(TARGET_DIE_SIZE_UM),
        "die_frame_matches_target": dimension_match,
        "full_gds_bounds_um": [
            gds_x_min,
            gds_y_min,
            gds_x_max,
            gds_y_max,
        ],
        "full_gds_extent_um": [
            gds_x_max - gds_x_min,
            gds_y_max - gds_y_min,
        ],
        "flattened_polygon_count": len(polygons),
        "layer_polygon_counts": layer_counts,
        "required_layers_present": not missing_layers,
        "missing_layers": missing_layers,
    }


def _scenario_key(row: dict[str, Any]) -> tuple[float, float, float]:
    return (
        round(float(row["voltage_tolerance_v"]), 9),
        round(float(row["coupling_drift"]), 9),
        round(float(row["noise_sigma"]), 9),
    )


def _verify_sweeps(
    results: dict[str, list[dict[str, Any]]],
) -> tuple[dict[str, Any], list[str]]:
    checks: dict[str, Any] = {}
    issues: list[str] = []
    all_records = [row for rows in results.values() for row in rows]
    by_condition: dict[tuple[str, tuple[float, float, float]], dict[str, dict[str, Any]]] = (
        defaultdict(dict)
    )
    for row in all_records:
        key = (str(row["preset"]), _scenario_key(row))
        by_condition[key][str(row["step"])] = row

    truth_table_checks = 0
    gate_behavior_checks = 0
    readout_range_checks = 0
    loopback_checks = 0
    max_loopback_residual = {"LOOPBACK_1": 0.0, "LOOPBACK_2": 0.0}

    for (preset, scenario), steps in sorted(by_condition.items()):
        condition_label = (
            f"{preset} (bias tolerance {scenario[0]:+.3f} V, "
            f"coupling drift {scenario[1]:+.3f}, noise {scenario[2]:.3f})"
        )
        if set(steps) != EXPECTED_STEPS:
            missing = sorted(EXPECTED_STEPS - set(steps))
            extra = sorted(set(steps) - EXPECTED_STEPS)
            issues.append(
                f"{condition_label}: truth-table steps mismatch; "
                f"missing={missing}, extra={extra}"
            )
            continue
        truth_table_checks += 1

        idle = steps["IDLE_00"]
        gap = steps["GAP_MIX_01"]
        ppln = steps["PPLN_SUBTRACT_10"]
        combined = steps["COMBINED_11"]

        for row in steps.values():
            values = [float(row[channel]) for channel in READOUT_CHANNELS]
            if not all(math.isfinite(value) and 0.0 <= value <= 1.0 for value in values):
                issues.append(f"{condition_label}/{row['step']}: calibrated readout out of range")
            else:
                readout_range_checks += len(READOUT_CHANNELS)

            for channel, field, target in LOOPBACK_CHANNELS:
                measured = float(row[field])
                allowed_residual = min(
                    0.15,
                    max(0.025, 6.0 * scenario[2] / float(row["baseline_transmission"])),
                )
                residual = abs(measured - target)
                max_loopback_residual[channel] = max(
                    max_loopback_residual[channel],
                    residual,
                )
                if not math.isfinite(measured) or residual > allowed_residual:
                    issues.append(
                        f"{condition_label}/{row['step']}: {channel} residual "
                        f"{residual:.4f} exceeds noise-adjusted limit {allowed_residual:.4f}"
                    )
                else:
                    loopback_checks += 1

        if not (
            float(ppln["RO_1"]) < float(idle["RO_1"])
            and float(ppln["RO_2"]) < float(idle["RO_2"])
        ):
            issues.append(f"{condition_label}: PPLN subtractive response did not lower RO_1 and RO_2.")
        else:
            gate_behavior_checks += 1

        if not (
            float(gap["RO_3"]) > float(idle["RO_3"])
            and float(gap["RO_4"]) > float(idle["RO_4"])
        ):
            issues.append(f"{condition_label}: GaP mixing response did not raise RO_3 and RO_4.")
        else:
            gate_behavior_checks += 1

        if not (
            float(combined["RO_1"]) < float(idle["RO_1"])
            and float(combined["RO_3"]) > float(idle["RO_3"])
            and float(combined["RO_4"]) > float(idle["RO_4"])
        ):
            issues.append(f"{condition_label}: combined PPLN/GaP response failed expected channel directions.")
        else:
            gate_behavior_checks += 1

    checks = {
        "scenario_count": len(by_condition),
        "truth_table_scenarios_passed": truth_table_checks,
        "gate_behavior_checks_passed": gate_behavior_checks,
        "readout_values_checked": readout_range_checks,
        "loopback_values_checked": loopback_checks,
        "max_loopback_calibration_residual": max_loopback_residual,
        "expected_truth_table_steps": sorted(EXPECTED_STEPS),
    }
    return checks, issues


def _channel_metrics(
    results: dict[str, list[dict[str, Any]]],
) -> tuple[dict[str, dict[str, float]], dict[str, dict[str, Any]]]:
    channel_fields = {
        **{channel: channel for channel in READOUT_CHANNELS},
        **{name: field for name, field, _ in LOOPBACK_CHANNELS},
    }
    nominal_rows = results["nominal"]
    stress_rows = results["stress"]
    margins: dict[str, dict[str, float]] = {}
    worst_deltas: dict[str, dict[str, Any]] = {}

    nominal_by_step: dict[str, dict[str, float]] = {}
    for row in nominal_rows:
        nominal_by_step[str(row["step"])] = {
            channel: float(row[field])
            for channel, field in channel_fields.items()
        }

    for channel, field in channel_fields.items():
        nominal_values = [float(row[field]) for row in nominal_rows]
        stress_values = [float(row[field]) for row in stress_rows]
        margins[channel] = {
            "nominal_worst_case": min(min(value, 1.0 - value) for value in nominal_values),
            "stress_worst_case": min(min(value, 1.0 - value) for value in stress_values),
            "nominal_mean": float(np.mean(nominal_values)),
            "stress_mean": float(np.mean(stress_values)),
        }

        candidates = []
        for row in stress_rows:
            step = str(row["step"])
            delta = float(row[field]) - nominal_by_step[step][channel]
            candidates.append((abs(delta), delta, row))
        _, delta, row = max(candidates, key=lambda item: item[0])
        worst_deltas[channel] = {
            "delta": delta,
            "absolute_delta": abs(delta),
            "step": row["step"],
            "voltage_tolerance_v": row["voltage_tolerance_v"],
            "coupling_drift": row["coupling_drift"],
            "noise_sigma": row["noise_sigma"],
        }
    return margins, worst_deltas


def _write_chart(margins: dict[str, dict[str, float]]) -> None:
    labels = [*READOUT_CHANNELS, "LOOPBACK_1", "LOOPBACK_2"]
    nominal = [margins[label]["nominal_worst_case"] for label in labels]
    stress = [margins[label]["stress_worst_case"] for label in labels]
    x = np.arange(len(labels))
    width = 0.36

    figure, axis = plt.subplots(figsize=(11.5, 6.5), constrained_layout=True)
    axis.bar(x - width / 2, nominal, width, label="Nominal worst-case margin", color="#38bdf8")
    axis.bar(x + width / 2, stress, width, label="Stress worst-case margin", color="#fb7185")
    axis.set_xticks(x, labels)
    axis.set_ylim(0.0, 0.52)
    axis.set_ylabel("Margin to nearest normalized rail")
    axis.set_title("v5.0 Coupon Simulation — Nominal vs Stress Channel Margins")
    axis.grid(axis="y", alpha=0.25)
    axis.legend(frameon=False)
    axis.text(
        0.01,
        -0.17,
        "Margin = min(value, 1 − value) for loopback-calibrated signals in the [0, 1] range.",
        transform=axis.transAxes,
        fontsize=9,
    )
    figure.savefig(CHART_PATH, dpi=180, facecolor="white")
    plt.close(figure)


def _write_report(summary: dict[str, Any]) -> None:
    preset_lines = [
        "| Preset | Configurations | Records | Log validation |",
        "|---|---:|---:|---|",
    ]
    for name in PRESET_NAMES:
        item = summary["presets"][name]
        preset_lines.append(
            f"| `{name}` | {item['configuration_count']} | {item['record_count']} "
            f"| {item['validation_status']} |"
        )

    margin_lines = [
        "| Channel | Nominal worst-case rail margin | Stress worst-case rail margin |",
        "|---|---:|---:|",
    ]
    for channel, values in summary["channel_margins"].items():
        margin_lines.append(
            f"| {channel} | {values['nominal_worst_case']:.4f} "
            f"| {values['stress_worst_case']:.4f} |"
        )

    delta_lines = [
        "| Channel | Worst stress − nominal delta | Absolute shift | Step | Bias tolerance | Coupling drift |",
        "|---|---:|---:|---|---:|---:|",
    ]
    for channel, item in summary["worst_case_nominal_vs_stress"].items():
        delta_lines.append(
            f"| {channel} | {item['delta']:+.4f} | {item['absolute_delta']:.4f} "
            f"| {item['step']} | {item['voltage_tolerance_v']:+.3f} V "
            f"| {item['coupling_drift']:+.3f} |"
        )

    layout = summary["layout"]
    checks = summary["checks"]
    issues = summary["issues"]
    issue_text = "\n".join(f"- {issue}" for issue in issues) if issues else "- None."
    report = f"""# v5.0 Main-Layer Simulation Benchmarks

Generated: {summary['generated_utc']}

## Scope and model boundary

This is a deterministic software simulation using the local
`logic_gate_controller.py` model. It is not a measurement and does not connect
to laboratory instruments. The model covers the 9x9 broadband routing matrix,
PPLN subtractive response, (111)-GaP mixing response, loopback calibration,
and four readout channels.

## Layout check

- GDS: `{Path(layout['path']).name}`
- Die-frame bounds: `{layout['die_frame_bounds_um']}` um
- Die-frame size: `{layout['die_frame_size_um'][0]:.1f} x {layout['die_frame_size_um'][1]:.1f}` um
- Requested die-frame size: `{layout['target_die_size_um'][0]:.0f} x {layout['target_die_size_um'][1]:.0f}` um
- Die-frame size check: **{'PASS' if layout['die_frame_matches_target'] else 'FAIL'}**
- Full GDS hierarchy bounds including layout annotations: `{layout['full_gds_bounds_um']}` um
- Full hierarchy extent: `{layout['full_gds_extent_um'][0]:.1f} x {layout['full_gds_extent_um'][1]:.1f}` um
- Flattened polygons: {layout['flattened_polygon_count']}
- Polygon counts by required layer: `{layout['layer_polygon_counts']}`
- All required layers present: **{'PASS' if layout['required_layers_present'] else 'FAIL'}**

## Sweep results

{chr(10).join(preset_lines)}

- Truth-table scenarios passed: {checks['truth_table_scenarios_passed']} / {checks['scenario_count']}
- Gate-direction checks passed: {checks['gate_behavior_checks_passed']} / {checks['scenario_count'] * 3}
- Readout values checked: {checks['readout_values_checked']}
- Loopback values checked: {checks['loopback_values_checked']}
- Maximum calibrated loopback residuals from 0.90 / 0.60 reference: `{checks['max_loopback_calibration_residual']}`

## Calibrated channel margins

Margin is the distance to the nearest normalized rail, `min(value, 1 − value)`,
with valid normalized values in `[0, 1]`. The reported margin is the worst
(smallest) margin across all truth-table states in each preset.

{chr(10).join(margin_lines)}

## Worst-case stress deltas versus nominal

For each channel, the table reports the stress record with the largest absolute
shift from the nominal record at the same truth-table step.

{chr(10).join(delta_lines)}

## Issues

{issue_text}

## Output files

- `{SUMMARY_PATH.name}`
- `{REPORT_PATH.name}`
- `{CHART_PATH.name}`
- Per-preset JSON/CSV run logs in `readout_runs`
"""
    REPORT_PATH.write_text(report, encoding="utf-8")


def main() -> int:
    started = time.perf_counter()
    READOUT_DIR.mkdir(parents=True, exist_ok=True)
    layout = _inspect_layout(GDS_PATH)
    available_presets = {preset.name: preset for preset in sweep_presets()}
    missing_presets = [name for name in PRESET_NAMES if name not in available_presets]
    if missing_presets:
        raise RuntimeError(f"Controller is missing required sweep presets: {missing_presets}")

    pin_config = PinConfig()
    results: dict[str, list[dict[str, Any]]] = {}
    preset_summary: dict[str, dict[str, Any]] = {}
    issues: list[str] = []

    for name in PRESET_NAMES:
        preset = available_presets[name]
        json_path, csv_path = run_sweep(preset, pin_config, READOUT_DIR)
        validation = validate_run_log(json_path)
        payload = json.loads(json_path.read_text(encoding="utf-8"))
        records = payload["records"]
        results[name] = records
        configuration_count = (
            len(preset.voltage_tolerances_v)
            * len(preset.coupling_drifts)
            * len(preset.noise_sigmas)
        )
        preset_summary[name] = {
            "configuration_count": configuration_count,
            "record_count": len(records),
            "log_validation_status": validation["status"],
            "validation_status": validation["status"],
            "validation_warnings": validation["warnings"],
            "json_log": json_path.relative_to(ROOT).as_posix(),
            "csv_log": csv_path.relative_to(ROOT).as_posix(),
        }
        if len(records) != configuration_count * len(EXPECTED_STEPS):
            issues.append(
                f"{name}: expected {configuration_count * len(EXPECTED_STEPS)} "
                f"records but found {len(records)}."
            )
        if validation["status"] != "PASS":
            issues.extend(f"{name}: {warning}" for warning in validation["warnings"])

    truth_checks, truth_issues = _verify_sweeps(results)
    issues.extend(truth_issues)
    channel_margins, worst_deltas = _channel_metrics(results)
    _write_chart(channel_margins)

    if not layout["die_frame_matches_target"]:
        issues.append(
            f"Die frame is {layout['die_frame_size_um']} um; "
            f"expected {layout['target_die_size_um']} um."
        )
    if not layout["required_layers_present"]:
        issues.append(f"Required GDS layers are absent: {layout['missing_layers']}.")

    elapsed = time.perf_counter() - started
    summary: dict[str, Any] = {
        "project": "EMERGENT PROJECT",
        "simulation_only": True,
        "generated_utc": datetime.now(timezone.utc).isoformat(timespec="seconds"),
        "layout": layout,
        "model": {
            "grid": "9x9 broadband white-light routing matrix",
            "rod_a": "PPLN subtractive model",
            "rod_b": "(111)-GaP mixing model",
            "loopback_channels": ["LOOPBACK_1", "LOOPBACK_2"],
            "readout_channels": list(READOUT_CHANNELS),
            "simulation_config_defaults": {
                "grid_size": SimulationConfig().grid_size,
                "wavelengths_nm": list(SimulationConfig().wavelengths_nm),
                "nominal_bias_v": SimulationConfig().nominal_bias_v,
            },
        },
        "presets": preset_summary,
        "checks": truth_checks,
        "channel_margins": channel_margins,
        "worst_case_nominal_vs_stress": worst_deltas,
        "issues": issues,
        "status": "PASS" if not issues else "FAIL",
        "elapsed_seconds": elapsed,
        "output_files": {
            "report": REPORT_PATH.name,
            "summary_json": SUMMARY_PATH.name,
            "chart_png": CHART_PATH.name,
        },
    }
    SUMMARY_PATH.write_text(
        json.dumps(summary, indent=2, allow_nan=False),
        encoding="utf-8",
    )
    _write_report(summary)

    print("\nV5 MAIN SIMULATION BENCHMARK")
    print(
        f"{'PRESET':<20} {'CONFIGS':>8} {'RECORDS':>8} "
        f"{'LOG VALIDATION':>16} {'TRUTH/GATES':>14}"
    )
    for name in PRESET_NAMES:
        item = preset_summary[name]
        print(
            f"{name:<20} {item['configuration_count']:>8} "
            f"{item['record_count']:>8} {item['validation_status']:>16} "
            f"{'PASS' if not issues else 'CHECK':>14}"
        )
    print(f"\nOverall status: {summary['status']}")
    print(
        f"Die frame: {layout['die_frame_size_um'][0]:.1f} x "
        f"{layout['die_frame_size_um'][1]:.1f} um "
        f"(requested {TARGET_DIE_SIZE_UM[0]:.0f} x {TARGET_DIE_SIZE_UM[1]:.0f} um)"
    )
    print("\nWorst-case nominal-vs-stress deltas:")
    print(f"{'CHANNEL':<14} {'DELTA':>11} {'ABS SHIFT':>11} {'STEP':<20}")
    for channel, item in worst_deltas.items():
        print(
            f"{channel:<14} {item['delta']:>+11.5f} "
            f"{item['absolute_delta']:>11.5f} {item['step']:<20}"
        )
    if issues:
        print("\nIssues:")
        for issue in issues:
            print(f"- {issue}")
    print("\nOutput paths:")
    print(f"- ./{REPORT_PATH.name}")
    print(f"- ./{SUMMARY_PATH.name}")
    print(f"- ./{CHART_PATH.name}")
    print(f"- ./readout_runs/")
    return 0 if not issues else 1


if __name__ == "__main__":
    raise SystemExit(main())
