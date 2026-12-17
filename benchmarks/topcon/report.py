"""Accuracy accounting and output for the host benchmark."""

from collections import defaultdict
import csv
import json
import math
from pathlib import Path

from simulation import NAN, SCORED, angles, relative, wrap

STAGES = ("Raw accelerometer", "Calibrated", "Complementary", "Kalman Standalone",
          "Complementary + Kalman", "Moving Average", "Hybrid Final")
AXES = ("x", "y", "z")
MODES = ("absolute", "relative")
TARGETS = {"mae": .010, "rmse": .015, "max_error": .030}
MIN_COVERAGE = .80
MIN_SETTLED_SECONDS = .50


def errors(reference, estimated):
    dx = estimated[0] - reference[0]
    return (wrap(dx) if math.isfinite(dx) else NAN,
            estimated[1] - reference[1], estimated[2] - reference[2])


class Stats:
    def __init__(self):
        self.n = self.invalid = self.undefined_reference = 0
        self.bias = self.m2 = self.abs_sum = self.square_sum = 0.0
        self.minimum, self.maximum = math.inf, -math.inf

    def add(self, error, reference):
        if not math.isfinite(error):
            self.invalid += 1
            self.undefined_reference += not math.isfinite(reference)
            return
        self.n += 1
        change = error - self.bias
        self.bias += change / self.n
        self.m2 += change * (error - self.bias)
        self.abs_sum += abs(error)
        self.square_sum += error * error
        self.minimum = min(self.minimum, error)
        self.maximum = max(self.maximum, error)

    def result(self):
        return {"valid": self.n, "invalid": self.invalid, "undefined_reference": self.undefined_reference,
                "mae": self.abs_sum / self.n if self.n else None,
                "rmse": math.sqrt(self.square_sum / self.n) if self.n else None,
                "max_error": max(abs(self.minimum), abs(self.maximum)) if self.n else None,
                "bias": self.bias if self.n else None,
                "sd": math.sqrt(max(0, self.m2) / (self.n - 1)) if self.n > 1 else None,
                "peak_to_peak": self.maximum - self.minimum if self.n else None}


def representative(values, circular, minimum):
    finite = [v for v in values if math.isfinite(v)]
    if len(finite) < minimum or not finite:
        return NAN
    if not circular:
        return math.fsum(finite) / len(finite)
    sine = math.fsum(math.sin(math.radians(v)) for v in finite)
    cosine = math.fsum(math.cos(math.radians(v)) for v in finite)
    return math.degrees(math.atan2(sine, cosine)) if math.hypot(sine, cosine) > 1e-9 else NAN


def acceptance(axes, expected):
    return all(axis["valid"] == expected and axis["invalid"] == 0
               and all(axis[name] < limit for name, limit in TARGETS.items()) for axis in axes.values())


def finite_cells(values):
    return [v if math.isfinite(v) else "" for v in values]


def columns():
    return [f"{mode}_{kind}_{axis}" for mode in MODES for kind in ("ref", "est", "error") for axis in AXES]


def response(trace, start, target):
    """Relative to the first ramp slot. Missing observations interrupt the settling band."""
    normalized = [(t, (v - start) / (target - start)) for t, v in trace]
    t10 = next((t for t, v in normalized if v >= .10), None)
    t90 = next((t for t, v in normalized if v >= .90), None)
    unsettled = [i for i, (_, v) in enumerate(normalized) if not (abs(v - 1) <= .02)]
    first = unsettled[-1] + 1 if unsettled else 0
    settle = (normalized[first][0] if first < len(normalized)
              and normalized[-1][0] - normalized[first][0] >= MIN_SETTLED_SECONDS else None)
    peak = max((v for _, v in normalized if math.isfinite(v)), default=None)
    return {"t10_s": t10, "t90_s": t90, "settling_2pct_s": settle,
            "overshoot_deg": max(0, peak - 1) * abs(target - start) if peak is not None else None}


def drift(trace):
    valid = [(t, e) for t, e in trace if math.isfinite(e)]
    if len(valid) < 2:
        return None
    n = len(valid)
    center_t = math.fsum(t for t, _ in valid) / n
    center_e = math.fsum(e for _, e in valid) / n
    denominator = math.fsum((t - center_t) ** 2 for t, _ in valid)
    return (3600 * math.fsum((t - center_t) * (e - center_e) for t, e in valid) / denominator
            if denominator else None)


class Report:
    def __init__(self, output, label):
        self.output = Path(output)
        self.label = label
        self.stats = defaultdict(lambda: [Stats() for _ in AXES])
        self.noise = defaultdict(lambda: [0.0, 0])
        self.performance = []
        self.diagnostics = []
        self.scatter = defaultdict(list)
        self.traces = {}
        self.sample_file = (self.output / "samples.csv").open("w", encoding="utf-8", newline="")
        self.pair_file = (self.output / "pairs.csv").open("w", encoding="utf-8", newline="")
        self.samples, self.pairs = csv.writer(self.sample_file), csv.writer(self.pair_file)
        identifiers = ["provenance", "scenario", "dataset", "posture", "repetition", "filter"]
        self.samples.writerow(identifiers + ["phase", "sequence", "time_us", "elapsed_s", "status",
                                             "gap", "dynamic", "temperature_c"] + columns())
        self.pairs.writerow(identifiers + ["scheduled_slots", "minimum_valid_per_axis"] + columns())

    def __enter__(self):
        return self

    def __exit__(self, *exception):
        self.sample_file.close()
        self.pair_file.close()

    def add(self, scenario, dataset, resolution, stage, mode, ref, est):
        diff = errors(ref, est)
        for stats, error, reference in zip(self.stats[scenario, dataset, resolution, mode, stage], diff, ref):
            stats.add(error, reference)
        return finite_cells((*ref, *est, *diff))

    def session(self, scenario, rep, rows, estimates, metadata):
        origin = next(row.reference for row in rows if row.phase == "baseline" and row.reference is not None)
        after_baseline = (row for row in rows if row.runner_phase >= 9)
        windows = defaultdict(list)
        traces = defaultdict(list)
        start = None
        for row, estimate in zip(after_baseline, estimates, strict=True):
            if len(estimate) != 3 + len(STAGES) * 6 or int(estimate[0]) != row.sequence:
                raise ValueError("Production output and input sample sequence differ")
            if row.phase not in SCORED:
                continue
            if row.reference is None:
                raise ValueError("Every scored row requires an independent reference orientation")
            if start is None:
                start = row.time_us
            t = (row.time_us - start) / 1e6
            refs = (angles(row.reference), relative(origin, row.reference))
            for index, stage in enumerate(STAGES):
                begin = 3 + index * 6
                values = tuple(float(v) for v in estimate[begin:begin + 6])
                ident = (self.label, scenario, row.dataset, row.posture, rep, stage)
                cells = list(ident) + [row.phase, row.sequence, row.time_us, t, row.status,
                                       estimate[1], estimate[2], row.raw[-1]]
                for j, mode in enumerate(MODES):
                    est = values[j * 3:j * 3 + 3]
                    ref = refs[j]
                    cells.extend(self.add(scenario, row.dataset, "samples", stage, mode, ref, est))
                    if row.phase == "measure":
                        windows[ident, mode].append((ref, est))
                    if rep == 1 or scenario in {"dynamic", "temperature"}:
                        traces[stage, mode].append((t, ref, est, errors(ref, est)))
                self.samples.writerow(cells)
        for ident, mode in windows:
            if mode != "absolute":
                continue
            n = len(windows[ident, mode])
            minimum = math.ceil(n * MIN_COVERAGE)
            cells = list(ident) + [n, minimum]
            for name in MODES:
                window = windows[ident, name]
                ref, est = (tuple(representative([pair[side][axis] for pair in window], axis == 0,
                                                 minimum if side else 1)
                                  for axis in range(3)) for side in range(2))
                cells.extend(self.add(scenario, ident[2], "pairs", ident[-1], name, ref, est))
                self.scatter[scenario, ident[2], ident[-1], name].append((ref, est))
                if scenario in {"static", "ideal"}:
                    spreads = [Stats() for _ in AXES]
                    for reference, estimate in window:
                        for stats, error, expected in zip(spreads, errors(reference, estimate), reference):
                            stats.add(error, expected)
                    for axis, stats in zip(AXES, spreads):
                        if stats.n > 1:
                            pooled = self.noise[scenario, ident[2], name, ident[-1], axis]
                            pooled[0] += stats.m2
                            pooled[1] += stats.n - 1
            self.pairs.writerow(cells)
        if rep == 1:
            self.traces[scenario] = traces
        if scenario == "dynamic":
            self.diagnostics.append({"scenario": scenario, "repetition": rep, "response": {
                stage: response([(t, est[0]) for t, _, est, _ in traces[stage, "absolute"]],
                                .40, .90) for stage in STAGES}})
        if scenario == "temperature":
            self.diagnostics.append({"scenario": scenario, "repetition": rep, "error_drift_deg_per_hour": {
                stage: {mode: {axis: drift([(t, diff[i]) for t, _, _, diff in traces[stage, mode]])
                               for i, axis in enumerate(AXES)} for mode in MODES}
                for stage in STAGES}})
        self.performance.append({"scenario": scenario, "repetition": rep, **metadata,
                                 "baseline_reference_roll_pitch_deg": origin,
                                 "mean_update_us": metadata["total_update_us"] / metadata["frames"]})

    def finish(self, config):
        metrics = {}
        for (scenario, dataset, resolution, mode, stage), stats in self.stats.items():
            axes = dict(zip(AXES, (stat.result() for stat in stats)))
            modes = metrics.setdefault(scenario, {}).setdefault(dataset, {}).setdefault(resolution, {})
            modes.setdefault(mode, {})[stage] = {"axes": axes}
            if dataset == "standard" and resolution == "pairs" and scenario in {"ideal", "static"}:
                modes[mode][stage]["status"] = "PASS" if acceptance(axes, 65) else "FAIL"
        for (scenario, dataset, mode, stage, axis), (ss, degrees_of_freedom) in self.noise.items():
            entry = metrics[scenario][dataset]["samples"][mode][stage]
            entry["axes"][axis]["within_hold_sd"] = math.sqrt(ss / degrees_of_freedom)
        result = {"provenance": self.label, "configuration": config, "targets_deg": TARGETS,
                  "metrics": metrics, "diagnostics": self.diagnostics, "performance": self.performance}
        (self.output / "metrics.json").write_text(json.dumps(result, indent=2, allow_nan=False) + "\n",
                                                 encoding="utf-8")
        summary = self.summary(metrics, config)
        (self.output / "summary.md").write_text(summary, encoding="utf-8")
        return summary, metrics

    def summary(self, metrics, config):
        def show(value):
            return "—" if value is None else f"{value:.5f}"

        lines = ["# TOPCON GM-55 synthetic reference benchmark", "", f"**{self.label}**", "",
                 f"Production cadence {1e6 / config['firmware']['interval_us']:g} Hz. "
                 "Angle errors in degrees. Max Error is the largest axis maximum.", "",
                 "Standard PASS requires 65 valid pairs per axis and strict MAE/RMSE/Max thresholds "
                 "of 0.010°/0.015°/0.030° on every axis.", ""]
        for scenario, datasets in metrics.items():
            for dataset, groups in datasets.items():
                modes = groups.get("pairs", groups["samples"])
                for mode, entries in modes.items():
                    resolution = "pairs" if "pairs" in groups else "samples"
                    lines.extend([f"## {scenario} / {dataset} / {mode} / {resolution}", "",
                                  "| Filter | MAE X | MAE Y | MAE Z | RMSE X | RMSE Y | RMSE Z | Max Error | Status |",
                                  "|---|---:|---:|---:|---:|---:|---:|---:|---|"])
                    for stage, entry in entries.items():
                        axes = entry["axes"]
                        values = [axes[axis][metric] for metric in ("mae", "rmse") for axis in AXES]
                        maximum = [a["max_error"] for a in axes.values() if a["max_error"] is not None]
                        values.append(max(maximum, default=None))
                        lines.append("| " + " | ".join([stage, *map(show, values), entry.get("status", "—")]) + " |")
                    lines.append("")
        lines += ["See metrics.json for per-axis counts, bias, SD, peak-to-peak, response, drift, "
                  "calibration and host timing. Timing covers one production update for all seven stages.", ""]
        for diagnostic in self.diagnostics:
            if diagnostic["scenario"] == "dynamic":
                lines.extend(["## Dynamic 0.5° ramp · absolute roll", "",
                              "| Filter | t10 (s) | t90 (s) | Settling ±2% (s) | Overshoot (°) |",
                              "|---|---:|---:|---:|---:|"])
                for stage, result in diagnostic["response"].items():
                    lines.append("| " + " | ".join([stage, *map(show, result.values())]) + " |")
                lines.extend(["", "Settling requires a final continuous in-band interval of at least "
                              "0.50 s. A blank result indicates the test did not establish settling.", ""])
        return "\n".join(lines)
