"""Simulation-only control and virtual readout for the v0.7.2 test coupon.

This module does not communicate with laboratory instruments. A future
instrument driver can implement HardwareBackend without changing the
controller or log format.
"""

from __future__ import annotations

import csv
import json
import math
import random
import argparse
import zipfile
from abc import ABC, abstractmethod
from dataclasses import asdict, dataclass
from datetime import datetime, timezone
from pathlib import Path
from typing import Iterable, Mapping


READOUT_CHANNELS = ("RO_1", "RO_2", "RO_3", "RO_4")
LOOPBACK_CHANNELS = ("LOOPBACK_1", "LOOPBACK_2")


@dataclass(frozen=True)
class PinConfig:
    """Names of the top-bank pads and optical reference channels."""

    clk_in: str = "CLK_IN"
    ctrl_a: str = "CTRL_A"
    ctrl_b: str = "CTRL_B"
    trig: str = "TRIG"
    bias: str = "BIAS"
    ground: str = "GND"
    readout: tuple[str, ...] = READOUT_CHANNELS
    loopbacks: tuple[str, ...] = LOOPBACK_CHANNELS

    @property
    def top_bank_pads(self) -> tuple[str, ...]:
        return (
            self.clk_in,
            self.ctrl_a,
            self.ctrl_b,
            *self.readout,
            self.trig,
            self.bias,
            self.ground,
        )

    @property
    def all_channels(self) -> tuple[str, ...]:
        return (*self.readout, *self.loopbacks)

    def as_dict(self) -> dict[str, object]:
        return {
            "top_bank_pads": list(self.top_bank_pads),
            "readout_channels": list(self.readout),
            "loopback_channels": list(self.loopbacks),
        }


@dataclass(frozen=True)
class ControlState:
    """One simulated control setting; analog controls are normalized 0..1."""

    ctrl_a: float = 0.0
    ctrl_b: float = 0.0
    bias_v: float = 2.5
    clk_in: bool = False


@dataclass(frozen=True)
class GatePattern:
    """Named control pattern used by single-shot and sequence runs."""

    name: str
    ctrl_a: float
    ctrl_b: float
    bias_v: float = 2.5
    clk_in: bool = True


@dataclass(frozen=True)
class SimulationConfig:
    """Nominal optical model and optional fabrication/electrical variations."""

    grid_size: int = 9
    wavelengths_nm: tuple[float, ...] = (1310.0, 1450.0, 1550.0, 1650.0)
    nominal_bias_v: float = 2.5
    voltage_tolerance_v: float = 0.0
    coupling_drift: float = 0.0
    noise_sigma: float = 0.0
    random_seed: int = 7
    detector_offset: float = 0.02
    ppln_subtractive_strength: float = 0.45
    gap_mixing_strength: float = 0.22
    gap_mix_cross_term_scale: float = 0.18

    def __post_init__(self) -> None:
        if self.grid_size != 9:
            raise ValueError("The v0.7.2 coupon model requires a 9x9 grid.")
        if len(self.wavelengths_nm) != 4:
            raise ValueError("The simulator requires four wavelength bands.")
        if any(not math.isfinite(value) or value <= 0 for value in self.wavelengths_nm):
            raise ValueError("Wavelength values must be finite and positive.")
        if not math.isfinite(self.nominal_bias_v) or not 0.0 <= self.nominal_bias_v <= 5.0:
            raise ValueError("nominal_bias_v must be between 0 and 5 V.")
        if not math.isfinite(self.voltage_tolerance_v):
            raise ValueError("voltage_tolerance_v must be finite.")
        if not math.isfinite(self.coupling_drift) or not -0.5 <= self.coupling_drift <= 0.5:
            raise ValueError("coupling_drift must be between -0.5 and 0.5.")
        if not math.isfinite(self.noise_sigma) or not 0.0 <= self.noise_sigma <= 0.1:
            raise ValueError("noise_sigma must be between 0 and 0.1.")
        if not math.isfinite(self.detector_offset):
            raise ValueError("detector_offset must be finite.")
        if not 0.0 <= self.ppln_subtractive_strength <= 1.0:
            raise ValueError("ppln_subtractive_strength must be between 0 and 1.")
        if not 0.0 <= self.gap_mixing_strength <= 1.0:
            raise ValueError("gap_mixing_strength must be between 0 and 1.")
        if not 0.0 <= self.gap_mix_cross_term_scale <= 1.0:
            raise ValueError("gap_mix_cross_term_scale must be between 0 and 1.")


@dataclass(frozen=True)
class SweepPreset:
    """Named tolerance envelope for repeated truth-table sweeps."""

    name: str
    voltage_tolerances_v: tuple[float, ...]
    coupling_drifts: tuple[float, ...]
    noise_sigmas: tuple[float, ...]


class HardwareBackend(ABC):
    """Abstract interface separating gate logic from the physical/simulated IO."""

    @abstractmethod
    def set_control_state(self, state: ControlState) -> None:
        """Set CTRL_A, CTRL_B, BIAS, and CLK_IN."""

    @abstractmethod
    def trigger_pulse(self, pulse_width_s: float = 0.001) -> None:
        """Issue one trigger pulse."""

    @abstractmethod
    def read_channels(self) -> dict[str, float]:
        """Read RO_1..RO_4 and LOOPBACK_1..LOOPBACK_2."""

    @abstractmethod
    def reset_state(self) -> None:
        """Return the backend to its idle control state."""


# The longer name is retained for code that prefers an explicit base-class name.
BaseHardwareBackend = HardwareBackend


class SimulatedBackend(HardwareBackend):
    """Deterministic virtual 9x9 grid, dual-rod gate, detector, and loopbacks."""

    LOOPBACK_INPUT_LEVELS = (0.9, 0.6)

    def __init__(
        self,
        pin_config: PinConfig | None = None,
        config: SimulationConfig | None = None,
    ) -> None:
        self.pin_config = pin_config or PinConfig()
        self.config = config or SimulationConfig()
        self.rng = random.Random(self.config.random_seed)
        self.grid_x = tuple(range(self.config.grid_size))
        self.grid_y = tuple(range(self.config.grid_size))
        self.routing_matrix = tuple(
            tuple(math.exp(-abs(x - y) / 4.0) for x in self.grid_x)
            for y in self.grid_y
        )
        self.wavelengths_nm = self.config.wavelengths_nm
        self.channel_weights = self._make_channel_weights()
        self._state = ControlState(bias_v=self.config.nominal_bias_v)
        self._triggered = False

    def _make_channel_weights(self) -> dict[str, tuple[float, ...]]:
        widths_nm = (100.0, 90.0, 90.0, 100.0)
        weights: dict[str, tuple[float, ...]] = {}
        for channel_index, channel in enumerate(self.pin_config.readout):
            center = self.wavelengths_nm[channel_index]
            row = tuple(
                math.exp(-0.5 * ((wavelength - center) / widths_nm[channel_index]) ** 2)
                for wavelength in self.wavelengths_nm
            )
            weights[channel] = row
        return weights

    @staticmethod
    def _validate_control(value: float, name: str) -> None:
        if not math.isfinite(value) or not 0.0 <= value <= 1.0:
            raise ValueError(f"{name} must be finite and between 0 and 1.")

    def set_control_state(self, state: ControlState) -> None:
        self._validate_control(state.ctrl_a, "CTRL_A")
        self._validate_control(state.ctrl_b, "CTRL_B")
        if not math.isfinite(state.bias_v) or not 0.0 <= state.bias_v <= 5.0:
            raise ValueError("BIAS must be finite and between 0 and 5 V.")
        if not isinstance(state.clk_in, bool):
            raise TypeError("CLK_IN must be a bool.")
        self._state = state
        self._triggered = False

    def trigger_pulse(self, pulse_width_s: float = 0.001) -> None:
        if not math.isfinite(pulse_width_s) or not 0.0 < pulse_width_s <= 1.0:
            raise ValueError("pulse_width_s must be greater than 0 and at most 1.")
        self._triggered = True

    def _grid_factor(self, channel_index: int) -> float:
        route_values = tuple(
            self.routing_matrix[row][(row + 2 * channel_index) % self.config.grid_size]
            for row in self.grid_y
        )
        return sum(route_values) / len(route_values)

    def _ideal_readouts(self) -> dict[str, float]:
        state = self._state
        effective_bias = min(
            5.0,
            max(0.0, state.bias_v + self.config.voltage_tolerance_v),
        )
        bias_drive = effective_bias / 5.0
        clock_drive = 1.0 if state.clk_in else 0.85
        ppln_drive = state.ctrl_a * (0.3 + 0.7 * bias_drive) * clock_drive
        gap_drive = (
            state.ctrl_b
            * (0.3 + 0.7 * bias_drive)
            * clock_drive
            * (0.5 + 0.5 * state.ctrl_a)
        )

        base: list[float] = []
        for index, channel in enumerate(self.pin_config.readout):
            spectral = sum(self.channel_weights[channel]) / len(self.wavelengths_nm)
            route = self._grid_factor(index)
            base.append(0.2 + 0.65 * (0.6 * spectral + 0.4 * route))

        ro1 = base[0] * (
            1.0 - self.config.ppln_subtractive_strength * ppln_drive
        )
        ro2 = base[1] * (
            1.0 - 0.25 * ppln_drive * self.config.ppln_subtractive_strength
        )
        ro3 = base[2] + (
            self.config.gap_mixing_strength
            * gap_drive
            * math.sqrt(base[0] * base[1])
        )
        ro4 = base[3] + (
            self.config.gap_mix_cross_term_scale
            * gap_drive
            * math.sqrt(base[1] * base[2])
        )
        return {
            self.pin_config.readout[0]: min(1.0, max(0.0, ro1)),
            self.pin_config.readout[1]: min(1.0, max(0.0, ro2)),
            self.pin_config.readout[2]: min(1.0, max(0.0, ro3)),
            self.pin_config.readout[3]: min(1.0, max(0.0, ro4)),
        }

    def _sample(self, value: float) -> float:
        return value + self.rng.gauss(0.0, self.config.noise_sigma)

    def read_channels(self) -> dict[str, float]:
        if not self._triggered:
            raise RuntimeError("Readout requested before a trigger pulse.")

        transmission = 0.82 * (1.0 - self.config.coupling_drift)
        transmission = min(1.0, max(0.05, transmission))
        offset = self.config.detector_offset
        readings = {
            channel: self._sample(signal * transmission + offset)
            for channel, signal in self._ideal_readouts().items()
        }
        for channel, reference_level in zip(
            self.pin_config.loopbacks,
            self.LOOPBACK_INPUT_LEVELS,
        ):
            readings[channel] = self._sample(reference_level * transmission + offset)
        self._triggered = False
        return readings

    def reset_state(self) -> None:
        self._state = ControlState(bias_v=self.config.nominal_bias_v)
        self._triggered = False


@dataclass(frozen=True)
class CalibrationResult:
    timestamp_utc: str
    loopback_1_raw: float
    loopback_2_raw: float
    baseline_transmission: float
    detector_offset: float
    baseline_readouts: Mapping[str, float]


class LogicGateController:
    """Calibrates the loopbacks, runs gate patterns, and writes JSON/CSV logs."""

    def __init__(
        self,
        backend: HardwareBackend,
        pin_config: PinConfig | None = None,
        output_dir: Path | None = None,
    ) -> None:
        self.backend = backend
        self.pin_config = pin_config or PinConfig()
        self.output_dir = output_dir or Path(__file__).resolve().parent / "readout_runs"
        self.calibration: CalibrationResult | None = None

    @staticmethod
    def _timestamp() -> str:
        return datetime.now(timezone.utc).isoformat(timespec="milliseconds")

    def _calibrate_value(self, raw_value: float, calibration: CalibrationResult) -> float:
        value = (raw_value - calibration.detector_offset) / calibration.baseline_transmission
        return min(1.0, max(0.0, value))

    def calibrate_loopbacks(self) -> CalibrationResult:
        self.backend.reset_state()
        nominal_bias = getattr(
            getattr(self.backend, "config", None),
            "nominal_bias_v",
            2.5,
        )
        self.backend.set_control_state(ControlState(bias_v=nominal_bias))
        self.backend.trigger_pulse()
        raw = self.backend.read_channels()
        self._validate_channels(raw)

        loopback_1 = raw[self.pin_config.loopbacks[0]]
        loopback_2 = raw[self.pin_config.loopbacks[1]]
        level_1, level_2 = SimulatedBackend.LOOPBACK_INPUT_LEVELS
        transmission = (loopback_1 - loopback_2) / (level_1 - level_2)
        if not math.isfinite(transmission) or transmission <= 0.0:
            raise RuntimeError("Loopback calibration produced invalid transmission.")
        offset = loopback_1 - level_1 * transmission
        calibration = CalibrationResult(
            timestamp_utc=self._timestamp(),
            loopback_1_raw=loopback_1,
            loopback_2_raw=loopback_2,
            baseline_transmission=transmission,
            detector_offset=offset,
            baseline_readouts={
                channel: min(1.0, max(0.0, (raw[channel] - offset) / transmission))
                for channel in self.pin_config.readout
            },
        )
        self.calibration = calibration
        return calibration

    def _validate_channels(self, readings: Mapping[str, float]) -> None:
        missing = [channel for channel in self.pin_config.all_channels if channel not in readings]
        if missing:
            raise ValueError(f"Backend omitted required channel(s): {', '.join(missing)}")
        for channel in self.pin_config.all_channels:
            if not math.isfinite(readings[channel]):
                raise ValueError(f"Backend returned a non-finite value for {channel}.")

    def _capture(self, pattern: GatePattern, step_index: int) -> dict[str, object]:
        if self.calibration is None:
            self.calibrate_loopbacks()
        assert self.calibration is not None
        self.backend.set_control_state(
            ControlState(
                ctrl_a=pattern.ctrl_a,
                ctrl_b=pattern.ctrl_b,
                bias_v=pattern.bias_v,
                clk_in=pattern.clk_in,
            )
        )
        self.backend.trigger_pulse()
        raw = self.backend.read_channels()
        self._validate_channels(raw)
        calibrated = {
            channel: self._calibrate_value(raw[channel], self.calibration)
            for channel in self.pin_config.readout
        }
        baseline = self.calibration.baseline_readouts
        return {
            "timestamp_utc": self._timestamp(),
            "step_index": step_index,
            "step": pattern.name,
            "control_state": asdict(
                ControlState(
                    ctrl_a=pattern.ctrl_a,
                    ctrl_b=pattern.ctrl_b,
                    bias_v=pattern.bias_v,
                    clk_in=pattern.clk_in,
                )
            ),
            "raw_readouts": {channel: raw[channel] for channel in self.pin_config.readout},
            "calibrated_readouts": calibrated,
            "loopbacks": {channel: raw[channel] for channel in self.pin_config.loopbacks},
            "loopbacks_calibrated": {
                channel: self._calibrate_value(raw[channel], self.calibration)
                for channel in self.pin_config.loopbacks
            },
            "gate_summary": {
                "ppln_subtractive_delta": baseline[self.pin_config.readout[0]]
                - calibrated[self.pin_config.readout[0]],
                "gap_mixing_delta": (
                    calibrated[self.pin_config.readout[2]]
                    - baseline[self.pin_config.readout[2]]
                    + calibrated[self.pin_config.readout[3]]
                    - baseline[self.pin_config.readout[3]]
                ),
                "strongest_readout": max(calibrated, key=calibrated.get),
            },
        }

    def run_single_shot(self, pattern: GatePattern) -> dict[str, object]:
        """Run, calibrate, log, and return a single gate/readout shot."""
        if self.calibration is None:
            self.calibrate_loopbacks()
        record = self._capture(pattern, 1)
        self._save_run([record])
        return record

    def run_sequence(
        self,
        patterns: Iterable[GatePattern],
        save_log: bool = True,
    ) -> list[dict[str, object]]:
        """Run a sequence using one loopback calibration and save one run log."""
        pattern_list = list(patterns)
        if not pattern_list:
            raise ValueError("At least one gate pattern is required.")
        if self.calibration is None:
            self.calibrate_loopbacks()
        records = [
            self._capture(pattern, step_index)
            for step_index, pattern in enumerate(pattern_list, start=1)
        ]
        if save_log:
            self._save_run(records)
        return records

    def _save_run(self, records: list[dict[str, object]]) -> tuple[Path, Path]:
        if self.calibration is None:
            raise RuntimeError("Cannot write run log before loopback calibration.")
        self.output_dir.mkdir(parents=True, exist_ok=True)
        run_id = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S_%fZ")
        json_path = self.output_dir / f"readout_{run_id}.json"
        csv_path = self.output_dir / f"readout_{run_id}.csv"
        payload = {
            "run_id": run_id,
            "layout": "dual_rod_logic_readout_v0_7_2",
            "pin_map": self.pin_config.as_dict(),
            "calibration": asdict(self.calibration),
            "grid": {
                "size": "9x9",
                "wavelength_bands_nm": list(
                    getattr(
                        getattr(self.backend, "config", None),
                        "wavelengths_nm",
                        (1310.0, 1450.0, 1550.0, 1650.0),
                    )
                ),
            },
            "records": records,
        }
        json_path.write_text(json.dumps(payload, indent=2), encoding="utf-8")

        fieldnames = [
            "run_id",
            "step_index",
            "step",
            "ctrl_a",
            "ctrl_b",
            "bias_v",
            "clk_in",
            "trig",
            "gnd",
            "loopback_1_raw",
            "loopback_2_raw",
            "loopback_1_calibrated",
            "loopback_2_calibrated",
            "ppln_subtractive_delta",
            "gap_mixing_delta",
            "strongest_readout",
        ]
        fieldnames.extend(f"{channel}_raw" for channel in self.pin_config.readout)
        fieldnames.extend(f"{channel}_calibrated" for channel in self.pin_config.readout)
        with csv_path.open("w", newline="", encoding="utf-8") as handle:
            writer = csv.DictWriter(handle, fieldnames=fieldnames)
            writer.writeheader()
            for record in records:
                state = record["control_state"]
                raw_readouts = record["raw_readouts"]
                calibrated_readouts = record["calibrated_readouts"]
                loopbacks = record["loopbacks"]
                loopbacks_calibrated = record["loopbacks_calibrated"]
                summary = record["gate_summary"]
                row: dict[str, object] = {
                    "run_id": run_id,
                    "step_index": record["step_index"],
                    "step": record["step"],
                    "ctrl_a": state["ctrl_a"],
                    "ctrl_b": state["ctrl_b"],
                    "bias_v": state["bias_v"],
                    "clk_in": state["clk_in"],
                    "trig": state["clk_in"],
                    "gnd": 0.0,
                    "loopback_1_raw": loopbacks[self.pin_config.loopbacks[0]],
                    "loopback_2_raw": loopbacks[self.pin_config.loopbacks[1]],
                    "loopback_1_calibrated": loopbacks_calibrated[self.pin_config.loopbacks[0]],
                    "loopback_2_calibrated": loopbacks_calibrated[self.pin_config.loopbacks[1]],
                    "ppln_subtractive_delta": summary["ppln_subtractive_delta"],
                    "gap_mixing_delta": summary["gap_mixing_delta"],
                    "strongest_readout": summary["strongest_readout"],
                }
                row.update({f"{channel}_raw": raw_readouts[channel] for channel in self.pin_config.readout})
                row.update(
                    {
                        f"{channel}_calibrated": calibrated_readouts[channel]
                        for channel in self.pin_config.readout
                    }
                )
                writer.writerow(row)
        return json_path, csv_path


def demo_patterns(nominal_bias_v: float = 2.5) -> tuple[GatePattern, ...]:
    """Return a simple two-control truth table for the two rod stages."""
    return (
        GatePattern("IDLE_00", 0.0, 0.0, nominal_bias_v, False),
        GatePattern("GAP_MIX_01", 0.0, 1.0, nominal_bias_v, True),
        GatePattern("PPLN_SUBTRACT_10", 1.0, 0.0, nominal_bias_v, True),
        GatePattern("COMBINED_11", 1.0, 1.0, nominal_bias_v, True),
    )


def sweep_presets() -> tuple[SweepPreset, ...]:
    """Return conservative, nominal, and stress presets."""
    return (
        SweepPreset("nominal", (0.0,), (0.0,), (0.001,)),
        SweepPreset("fabrication_bias", (-0.10, -0.05, 0.0, 0.05, 0.10), (0.0,), (0.001,)),
        SweepPreset("bias_tolerance_sweep", (-0.15, -0.10, -0.05, 0.0, 0.05, 0.10, 0.15), (0.0,), (0.001,)),
        SweepPreset("coupling_drift", (0.0,), (-0.10, -0.05, 0.0, 0.05, 0.10), (0.001,)),
        SweepPreset("coupling_drift_sweep", (0.0,), (-0.15, -0.10, -0.05, 0.0, 0.05, 0.10, 0.15), (0.001,)),
        SweepPreset("stress", (-0.10, 0.10), (-0.10, 0.10), (0.005, 0.010)),
    )


def run_sweep(
    preset: SweepPreset,
    pin_config: PinConfig,
    output_dir: Path,
    nominal_bias_v: float = 2.5,
) -> tuple[Path, Path]:
    """Run one truth table for every tolerance combination in a preset."""
    rows: list[dict[str, object]] = []
    for voltage_index, voltage_tolerance in enumerate(preset.voltage_tolerances_v):
        for drift_index, coupling_drift in enumerate(preset.coupling_drifts):
            for noise_index, noise_sigma in enumerate(preset.noise_sigmas):
                config = SimulationConfig(
                    nominal_bias_v=nominal_bias_v,
                    voltage_tolerance_v=voltage_tolerance,
                    coupling_drift=coupling_drift,
                    noise_sigma=noise_sigma,
                    random_seed=1000 + 100 * voltage_index + 10 * drift_index + noise_index,
                )
                backend = SimulatedBackend(pin_config=pin_config, config=config)
                controller = LogicGateController(
                    backend=backend,
                    pin_config=pin_config,
                    output_dir=output_dir,
                )
                calibration = controller.calibrate_loopbacks()
                records = controller.run_sequence(
                    demo_patterns(nominal_bias_v),
                    save_log=False,
                )
                for record in records:
                    state = record["control_state"]
                    calibrated = record["calibrated_readouts"]
                    raw = record["raw_readouts"]
                    summary = record["gate_summary"]
                    loopback_1 = record["loopbacks"][pin_config.loopbacks[0]]
                    loopback_2 = record["loopbacks"][pin_config.loopbacks[1]]
                    loopback_1_cal = (
                        loopback_1 - calibration.detector_offset
                    ) / calibration.baseline_transmission
                    loopback_2_cal = (
                        loopback_2 - calibration.detector_offset
                    ) / calibration.baseline_transmission
                    row: dict[str, object] = {
                        "preset": preset.name,
                        "voltage_tolerance_v": voltage_tolerance,
                        "coupling_drift": coupling_drift,
                        "noise_sigma": noise_sigma,
                        "step": record["step"],
                        "ctrl_a": state["ctrl_a"],
                        "ctrl_b": state["ctrl_b"],
                        "bias_v": state["bias_v"],
                        "clock": state["clk_in"],
                        "trig": state["clk_in"],
                        "gnd": 0.0,
                        "loopback_1_raw": loopback_1,
                        "loopback_2_raw": loopback_2,
                        "loopback_1_calibrated": loopback_1_cal,
                        "loopback_2_calibrated": loopback_2_cal,
                        "baseline_transmission": calibration.baseline_transmission,
                        "detector_offset": calibration.detector_offset,
                        "ppln_subtractive_delta": summary["ppln_subtractive_delta"],
                        "gap_mixing_delta": summary["gap_mixing_delta"],
                    }
                    for channel in pin_config.readout:
                        row[channel] = calibrated[channel]
                        row[f"{channel}_raw"] = raw[channel]
                    rows.append(row)

    output_dir.mkdir(parents=True, exist_ok=True)
    run_id = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S_%fZ")
    json_path = output_dir / f"sweep_{preset.name}_{run_id}.json"
    csv_path = output_dir / f"sweep_{preset.name}_{run_id}.csv"
    json_path.write_text(
        json.dumps(
            {
                "run_id": run_id,
                "layout": "dual_rod_logic_readout_v0_7_2",
                "preset": asdict(preset),
                "row_count": len(rows),
                "records": rows,
            },
            indent=2,
        ),
        encoding="utf-8",
    )
    fieldnames = [
        "preset",
        "voltage_tolerance_v",
        "coupling_drift",
        "noise_sigma",
        "step",
        "ctrl_a",
        "ctrl_b",
        "bias_v",
        "clock",
        "trig",
        "gnd",
        "loopback_1_raw",
        "loopback_2_raw",
        "loopback_1_calibrated",
        "loopback_2_calibrated",
        "baseline_transmission",
        "detector_offset",
        "ppln_subtractive_delta",
        "gap_mixing_delta",
        *pin_config.readout,
        *(f"{channel}_raw" for channel in pin_config.readout),
    ]
    with csv_path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)
    return json_path, csv_path


def validate_run_log(log_path: str | Path) -> dict[str, object]:
    """Validate JSON or CSV run/sweep fields and print a per-step summary."""
    path = Path(log_path)
    if not path.is_file():
        raise FileNotFoundError(f"Run log not found: {path}")

    warnings: list[str] = []
    passed = 0
    pin_config = PinConfig()
    suffix = path.suffix.lower()

    if suffix == ".json":
        payload = json.loads(path.read_text(encoding="utf-8"))
        pin_map = payload.get("pin_map")
        if pin_map:
            top_pads = pin_map.get("top_bank_pads", [])
            if set(pin_config.top_bank_pads) != set(top_pads):
                warnings.append(
                    "JSON top-bank pads do not match CLK_IN, CTRL_A, CTRL_B, "
                    "RO_1..RO_4, TRIG, BIAS, GND"
                )
            else:
                passed += 1
        calibration = payload.get("calibration")
        if isinstance(calibration, dict):
            for key in (
                "loopback_1_raw",
                "loopback_2_raw",
                "baseline_transmission",
                "detector_offset",
            ):
                value = calibration.get(key)
                if not isinstance(value, (int, float)) or not math.isfinite(value):
                    warnings.append(f"Invalid calibration value: {key}")
                else:
                    if key == "baseline_transmission" and not 0.05 <= float(value) <= 1.20:
                        warnings.append(
                            f"Out-of-range loopback baseline_transmission: {value}"
                        )
                    elif key == "detector_offset" and not -0.20 <= float(value) <= 0.20:
                        warnings.append(
                            f"Out-of-range detector_offset/drift: {value}"
                        )
                    elif key in ("loopback_1_raw", "loopback_2_raw") and not 0.0 <= float(value) <= 1.20:
                        warnings.append(f"Out-of-range {key}: {value}")
                    passed += 1
        records = payload.get("records", [])
        if not records:
            warnings.append("JSON log contains no run records")
        for record in records:
            if "control_state" in record:
                state = record["control_state"]
                step = record.get("step", f"step-{record.get('step_index', '?')}")
                readouts = record.get("calibrated_readouts", {})
                loopbacks = record.get("loopbacks", {})
                values = {
                    "CTRL_A": state.get("ctrl_a"),
                    "CTRL_B": state.get("ctrl_b"),
                    "BIAS": state.get("bias_v"),
                    "LOOPBACK_1": loopbacks.get(pin_config.loopbacks[0]),
                    "LOOPBACK_2": loopbacks.get(pin_config.loopbacks[1]),
                    **{channel: readouts.get(channel) for channel in pin_config.readout},
                }
            else:
                step = record.get("step", "record")
                values = {
                    "CTRL_A": record.get("ctrl_a"),
                    "CTRL_B": record.get("ctrl_b"),
                    "BIAS": record.get("bias_v"),
                    "LOOPBACK_1": record.get("loopback_1_raw"),
                    "LOOPBACK_2": record.get("loopback_2_raw"),
                    **{channel: record.get(channel) for channel in pin_config.readout},
                }

            bad = [
                name for name, value in values.items()
                if not isinstance(value, (int, float, bool))
                or not math.isfinite(float(value))
            ]
            bad.extend(
                name for name, value in values.items()
                if isinstance(value, (int, float))
                and (
                    (name in ("LOOPBACK_1", "LOOPBACK_2")
                     and not 0.0 <= float(value) <= 1.2)
                    or (name in pin_config.readout
                        and not 0.0 <= float(value) <= 1.0)
                    or (name in ("CTRL_A", "CTRL_B") and not 0.0 <= float(value) <= 1.0)
                    or (name == "BIAS" and not 0.0 <= float(value) <= 5.0)
                )
            )
            if bad:
                unique_bad = list(dict.fromkeys(bad))
                warnings.append(f"{step}: invalid/out-of-bounds fields: {', '.join(unique_bad)}")
            else:
                passed += 1
            print(
                f"{'PASS' if not bad else 'WARN'} {step}: "
                + ", ".join(f"{name}={value}" for name, value in values.items())
            )
    elif suffix == ".csv":
        with path.open("r", newline="", encoding="utf-8") as handle:
            rows = list(csv.DictReader(handle))
        if not rows:
            warnings.append("CSV log contains no rows")
        for row_index, row in enumerate(rows, start=1):
            step = row.get("step", f"row-{row_index}")
            values = {
                "CTRL_A": row.get("ctrl_a"),
                "CTRL_B": row.get("ctrl_b"),
                "BIAS": row.get("bias_v"),
                "LOOPBACK_1": row.get("loopback_1_raw"),
                "LOOPBACK_2": row.get("loopback_2_raw"),
                **{channel: row.get(f"{channel}_calibrated", row.get(channel)) for channel in pin_config.readout},
            }
            if "baseline_transmission" in row:
                values["BASELINE_TRANSMISSION"] = row["baseline_transmission"]
            if "detector_offset" in row:
                values["DETECTOR_OFFSET"] = row["detector_offset"]
            parsed: dict[str, float | bool] = {}
            bad: list[str] = []
            for name, value in values.items():
                if name == "BIAS" and value is None:
                    bad.append(name)
                    continue
                try:
                    parsed[name] = float(value)
                except (TypeError, ValueError):
                    bad.append(name)
            if parsed:
                bad.extend(
                    name for name, value in parsed.items()
                    if (
                        (name in ("LOOPBACK_1", "LOOPBACK_2")
                         and not 0.0 <= value <= 1.2)
                        or (name in pin_config.readout
                            and not 0.0 <= value <= 1.0)
                        or (name in ("CTRL_A", "CTRL_B") and not 0.0 <= value <= 1.0)
                        or (name == "BIAS" and not 0.0 <= value <= 5.0)
                        or (name == "BASELINE_TRANSMISSION" and not 0.05 <= value <= 1.20)
                        or (name == "DETECTOR_OFFSET" and not -0.20 <= value <= 0.20)
                    )
                )
            if bad:
                unique_bad = list(dict.fromkeys(bad))
                warnings.append(f"{step}: invalid/out-of-bounds fields: {', '.join(unique_bad)}")
            else:
                passed += 1
            print(
                f"{'PASS' if not bad else 'WARN'} {step}: "
                + ", ".join(f"{name}={value}" for name, value in values.items())
            )
    else:
        raise ValueError("Log path must be a .json or .csv file")

    status = "PASS" if not warnings else "WARN"
    print(f"{status} summary: {path.name} | {passed} checks passed | {len(warnings)} warnings")
    for warning in warnings:
        print(f"WARN: {warning}")
    return {
        "path": str(path),
        "status": status,
        "checks_passed": passed,
        "warnings": warnings,
    }


def update_project_bundle(
    zip_path: str | Path | None = None,
) -> Path:
    """Pack the layout, palette, README, and controller into the project bundle."""
    if zip_path is None:
        zip_path = Path(__file__).resolve().parent / "dual_rod_logic_readout_v0_7_2_bundle.zip"
    zip_path = Path(zip_path)
    project_dir = zip_path.parent
    required = [
        "dual_rod_logic_readout_v0_7_2.gds",
        "dual_rod_v0_7_2.lyp",
        "logic_gate_controller.py",
    ]
    readme_name = "README.md" if (project_dir / "README.md").is_file() else "README.txt"
    if (project_dir / readme_name).is_file():
        required.append(readme_name)
    if (project_dir / "TRACK_A_NOTES.md").is_file():
        required.append("TRACK_A_NOTES.md")
    missing = [name for name in required if not (project_dir / name).is_file()]
    if missing:
        raise FileNotFoundError("Missing bundle files: " + ", ".join(missing))

    project_dir.mkdir(parents=True, exist_ok=True)
    with zipfile.ZipFile(zip_path, "w", compression=zipfile.ZIP_DEFLATED) as archive:
        for name in required:
            archive.write(project_dir / name, arcname=name)
        bundler_name = "bundle_emergent_v0_7_2.py"
        if (project_dir / bundler_name).is_file():
            archive.write(project_dir / bundler_name, arcname=bundler_name)
        readout_dir = project_dir / "readout_runs"
        if readout_dir.is_dir():
            for log_path in sorted((*readout_dir.glob("*.json"), *readout_dir.glob("*.csv"))):
                archive.write(log_path, arcname=f"readout_runs/{log_path.name}")
    with zipfile.ZipFile(zip_path, "r") as archive:
        bad_entry = archive.testzip()
        if bad_entry:
            raise RuntimeError(f"Corrupt ZIP entry: {bad_entry}")
    print(f"Bundle updated: {zip_path} ({zip_path.stat().st_size} bytes)")
    return zip_path


def run_combined_sweep(
    preset_names: list[str],
    pin_config: PinConfig,
    output_dir: Path,
) -> tuple[Path, Path]:
    """Run named presets and export one combined JSON/CSV sweep summary."""
    preset_map = {preset.name: preset for preset in sweep_presets()}
    combined: list[dict[str, object]] = []
    for name in preset_names:
        if name not in preset_map:
            raise ValueError(f"Unknown sweep preset: {name}")
        json_path, _ = run_sweep(preset_map[name], pin_config, output_dir)
        payload = json.loads(json_path.read_text(encoding="utf-8"))
        combined.extend(payload["records"])

    run_id = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S_%fZ")
    json_path = output_dir / f"sweep_combined_{run_id}.json"
    csv_path = output_dir / f"sweep_combined_{run_id}.csv"
    json_path.write_text(
        json.dumps(
            {
                "run_id": run_id,
                "layout": "dual_rod_logic_readout_v0_7_2",
                "preset_names": preset_names,
                "row_count": len(combined),
                "records": combined,
            },
            indent=2,
        ),
        encoding="utf-8",
    )
    fieldnames = [
        "preset", "voltage_tolerance_v", "coupling_drift", "noise_sigma",
        "step", "ctrl_a", "ctrl_b", "bias_v", "clock",
        "trig", "gnd",
        "loopback_1_raw", "loopback_2_raw",
        "loopback_1_calibrated", "loopback_2_calibrated",
        "baseline_transmission",
        "detector_offset", "ppln_subtractive_delta", "gap_mixing_delta",
        *pin_config.readout,
        *(f"{channel}_raw" for channel in pin_config.readout),
    ]
    with csv_path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(combined)
    return json_path, csv_path


def print_worst_case_delta_summary(
    sweep_log_path: str | Path,
    pin_config: PinConfig | None = None,
) -> dict[str, object]:
    """Compare non-nominal sweep records against nominal values by gate step."""
    pin_config = pin_config or PinConfig()
    path = Path(sweep_log_path)
    payload = json.loads(path.read_text(encoding="utf-8"))
    records = payload.get("records", [])
    nominal = [row for row in records if row.get("preset") == "nominal"]
    if not nominal:
        return {
            "status": "WARN",
            "message": "No nominal preset found for worst-case comparison.",
            "largest_shifts": {},
        }

    nominal_by_step: dict[str, dict[str, float]] = {}
    for row in nominal:
        step = str(row["step"])
        nominal_by_step.setdefault(step, {})
        for channel in (*pin_config.readout, "LOOPBACK_1", "LOOPBACK_2"):
            key = channel if channel in pin_config.readout else (
                "loopback_1_raw"
                if channel == "LOOPBACK_1"
                else "loopback_2_raw"
            )
            value = row.get(key)
            if isinstance(value, (int, float)) and math.isfinite(value):
                nominal_by_step[step].setdefault(channel, [])
                nominal_by_step[step][channel].append(float(value))

    nominal_means: dict[str, dict[str, float]] = {}
    for step, channel_values in nominal_by_step.items():
        nominal_means[step] = {
            channel: sum(values) / len(values)
            for channel, values in channel_values.items()
        }

    largest: dict[str, dict[str, object]] = {}
    for row in records:
        preset = str(row.get("preset", ""))
        if preset in ("nominal", ""):
            continue
        step = str(row["step"])
        baseline = nominal_means.get(step, {})
        for channel in (*pin_config.readout, "LOOPBACK_1", "LOOPBACK_2"):
            key = channel if channel in pin_config.readout else (
                "loopback_1_raw"
                if channel == "LOOPBACK_1"
                else "loopback_2_raw"
            )
            value = row.get(key)
            if not isinstance(value, (int, float)) or channel not in baseline:
                continue
            shift = float(value) - baseline[channel]
            candidate = {
                "shift": shift,
                "absolute_shift": abs(shift),
                "preset": preset,
                "step": step,
                "voltage_tolerance_v": row.get("voltage_tolerance_v"),
                "coupling_drift": row.get("coupling_drift"),
            }
            if (
                channel not in largest
                or candidate["absolute_shift"] > largest[channel]["absolute_shift"]
            ):
                largest[channel] = candidate

    print("Worst-case shifts versus nominal:")
    if not largest:
        print("WARN: no comparable non-nominal channels found.")
    else:
        for channel in (*pin_config.readout, "LOOPBACK_1", "LOOPBACK_2"):
            if channel not in largest:
                continue
            item = largest[channel]
            print(
                f"{channel}: delta={item['shift']:+.6f}, "
                f"|delta|={item['absolute_shift']:.6f}, "
                f"preset={item['preset']}, step={item['step']}, "
                f"bias_tol={item['voltage_tolerance_v']}, "
                f"coupling_drift={item['coupling_drift']}"
            )

    return {
        "status": "PASS",
        "sweep_log": str(path),
        "largest_shifts": largest,
    }


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Simulation-only v0.7.2 gate truth table and tolerance sweeps."
    )
    available_presets = [preset.name for preset in sweep_presets()]
    parser.add_argument(
        "--sweep",
        choices=available_presets + ["all"],
        help="Run a tolerance/coupling sweep preset instead of only the demo.",
    )
    parser.add_argument(
        "--validate",
        nargs="?",
        const="latest",
        metavar="LOG_PATH",
        help="Validate a JSON/CSV run log; default selects the latest JSON log.",
    )
    parser.add_argument(
        "--bundle",
        action="store_true",
        help="Update the v0.7.2 project ZIP after the requested run.",
    )
    args = parser.parse_args()
    pin_config = PinConfig()
    output_dir = Path(__file__).resolve().parent / "readout_runs"

    if args.validate:
        if args.validate == "latest":
            candidates = sorted(
                (*output_dir.glob("*.json"), *output_dir.glob("*.csv")),
                key=lambda path: path.stat().st_mtime,
                reverse=True,
            )
            if not candidates:
                raise FileNotFoundError("No JSON or CSV run logs found in readout_runs")
            log_path = candidates[0]
        else:
            log_path = Path(args.validate)
            if not log_path.is_absolute():
                log_path = output_dir / log_path
        validate_run_log(log_path)

    if args.sweep:
        preset_names = (
            available_presets
            if args.sweep == "all"
            else [args.sweep]
        )
        json_path, csv_path = run_combined_sweep(preset_names, pin_config, output_dir)
        print(f"Combined sweep complete: {json_path.name}, {csv_path.name}")
        print_worst_case_delta_summary(json_path, pin_config)
        if args.bundle:
            update_project_bundle()
        return

    if args.bundle:
        update_project_bundle()

    simulation = SimulationConfig(
        voltage_tolerance_v=0.02,
        coupling_drift=0.01,
        noise_sigma=0.001,
        random_seed=17,
    )
    backend = SimulatedBackend(pin_config=pin_config, config=simulation)
    controller = LogicGateController(backend=backend, pin_config=pin_config)

    calibration = controller.calibrate_loopbacks()
    print(
        "Loopback calibration: "
        f"transmission={calibration.baseline_transmission:.4f}, "
        f"offset={calibration.detector_offset:.4f}, "
        f"LOOPBACK_1={calibration.loopback_1_raw:.4f}, "
        f"LOOPBACK_2={calibration.loopback_2_raw:.4f}"
    )

    records = controller.run_sequence(demo_patterns(simulation.nominal_bias_v))
    print(
        f"{'STEP':<20} {'CTRL_A':>6} {'CTRL_B':>6} {'RO_1':>8} "
        f"{'RO_2':>8} {'RO_3':>8} {'RO_4':>8}"
    )
    for record in records:
        state = record["control_state"]
        readouts = record["calibrated_readouts"]
        print(
            f"{record['step']:<20} {state['ctrl_a']:>6.2f} {state['ctrl_b']:>6.2f} "
            + " ".join(f"{readouts[channel]:>8.4f}" for channel in pin_config.readout)
        )
    print(
        f"Wrote timestamped JSON and CSV logs to "
        f"{controller.output_dir.resolve()}"
    )


if __name__ == "__main__":
    main()
