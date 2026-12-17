"""Compile and run the production MPU6050 pipeline against independent host reference data."""

import argparse
import csv
from dataclasses import asdict
import json
import math
import os
from pathlib import Path
import platform
import subprocess
import sys
import tempfile

from report import MIN_COVERAGE, MIN_SETTLED_SECONDS, Report
from simulation import (BASELINE, CUSTOM, FACES, LABEL, NAN, SCENARIOS, SCORED, STANDARD, STATUS,
                        Reading, load_profile, simulate)

HERE = Path(__file__).resolve().parent
SOURCE = HERE.parents[1] / "src"
REPLAY_LABEL = "CSV REPLAY — REFERENCE PROVENANCE UNVERIFIED"
REPLAY_COLUMNS = ("provenance", "phase", "dataset", "posture", "sequence", "time_us", "status",
                  "ax_g", "ay_g", "az_g", "gx_dps", "gy_dps", "gz_dps", "temperature_c",
                  "ref_roll_deg", "ref_pitch_deg")
PHASES = (*FACES, "gyro", "baseline", "transition", "settle", *SCORED)


def compile_runner(cxx, directory):
    modules = ("ComplementaryFilter", "KalmanFilter", "MovingAverageFilter", "InclinationPipeline",
               "SensorCalibration", "SignalStatistics", "TiltCalculator")
    executable = directory / ("production_runner.exe" if os.name == "nt" else "production_runner")
    flags = ["-std=c++17", "-O2", "-Wall", "-Wextra", "-Wpedantic", "-Werror"]
    env = os.environ.copy()
    env["PATH"] = os.pathsep.join([str(Path(cxx).parent), env["PATH"]])
    subprocess.run([cxx, *flags, "-I", SOURCE, HERE / "production_runner.cpp",
                    *(SOURCE / module / f"{module}.cpp" for module in modules), "-o", executable],
                   check=True, env=env)
    firmware = json.loads(subprocess.check_output([executable, "--describe"], env=env))
    compiler = subprocess.check_output([cxx, "--version"], env=env, text=True).splitlines()[0]
    return executable, env, firmware, compiler, flags


def execute(executable, env, directory, rows):
    request, reply = directory / "input.txt", directory / "output.csv"
    with request.open("w", encoding="ascii") as stream:
        for row in rows:
            fields = (row.runner_phase, row.sequence, row.time_us, STATUS[row.status], *row.raw)
            stream.write(" ".join(map(str, fields)) + "\n")
    with request.open("rb") as source, reply.open("wb") as destination:
        process = subprocess.run([executable], stdin=source, stdout=destination, stderr=subprocess.PIPE,
                                 text=True, env=env)
    if process.returncode:
        raise ValueError(f"Production pipeline: {process.stderr.strip()}")
    return reply, json.loads(process.stderr)


def export_replay(path, rows, label):
    with path.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(REPLAY_COLUMNS)
        for row in rows:
            writer.writerow((label, row.phase, row.dataset, row.posture, row.sequence, row.time_us,
                             row.status, *row.raw, *(row.reference or ("", ""))))


def read_replay(path):
    labels, rows = set(), []
    with path.open(encoding="utf-8-sig", newline="") as stream:
        reader = csv.DictReader(stream)
        required = set(REPLAY_COLUMNS) - {"provenance"}
        if not required <= set(reader.fieldnames or []):
            raise ValueError(f"Replay requires columns: {', '.join(REPLAY_COLUMNS[1:])}")
        for row in reader:
            try:
                phase, status = row["phase"], row["status"]
                if phase not in PHASES or status not in STATUS:
                    raise ValueError("Unknown phase or status")
                raw = tuple(float(row[name] or NAN) for name in REPLAY_COLUMNS[7:14])
                if status in {"valid", "gyro_saturated"} and not all(math.isfinite(v) for v in raw):
                    raise ValueError("Valid status requires finite acquisition values")
                x, y = (row[name] for name in REPLAY_COLUMNS[-2:])
                ref = (float(x), float(y)) if x and y else None
                if not x and y and abs(float(y)) == 90:
                    ref = (0.0, float(y))  # Only the signed pitch determines gravity at a pole.
                if (bool(x) != bool(y) and ref is None) or (ref and not all(
                        math.isfinite(v) and abs(v) <= limit for v, limit in zip(ref, (180, 90)))):
                    raise ValueError("Reference requires signed roll/pitch in ±180°/±90°")
                if phase in SCORED and ref is None:
                    raise ValueError("Scored rows need independent reference angles")
                sequence, now = int(row["sequence"]), int(row["time_us"])
                if not 0 < sequence <= 0xffffffff or not 0 <= now <= (1 << 63) - 1:
                    raise ValueError("Sequence or time_us outside production range")
                rows.append(Reading(phase, row["dataset"], row["posture"], sequence, now, status, raw, ref))
                labels.add(row.get("provenance"))
            except (ValueError, TypeError) as error:
                raise ValueError(f"Replay row {reader.line_num}: {error}") from error
    origins = {row.reference for row in rows if row.phase == "baseline" and row.reference is not None}
    if len(origins) != 1:
        raise ValueError("Replay requires one fixed independent orientation during the baseline phase")
    return rows, LABEL if LABEL in labels else REPLAY_LABEL


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cxx", default=os.environ.get("CXX", "g++"), help="GCC or Clang C++17 compiler")
    parser.add_argument("--out", type=Path, default=HERE / "output")
    parser.add_argument("--seed", type=int, default=302055)
    parser.add_argument("--scenario", choices=SCENARIOS, action="append", help="Repeat to select cases. Default: all.")
    parser.add_argument("--reference", choices=("ideal", "instrument"), default="ideal")
    parser.add_argument("--reference-sd-deg", type=float, default=.002,
                        help="Gaussian 1σ per reference axis in instrument mode, in degrees")
    parser.add_argument("--profile", type=Path, help="JSON overrides for documented sensor model defaults")
    parser.add_argument("--posture", type=float, nargs=2, action="append", metavar=("ROLL", "PITCH"),
                        help="Append a custom posture to the separate custom dataset")
    parser.add_argument("--save-input", action="store_true", help="Save a replay CSV per session")
    parser.add_argument("--replay", type=Path, help="Replay one raw session CSV with independent references")
    parser.add_argument("--no-plots", action="store_true", help="Skip figures when matplotlib is unavailable")
    options = parser.parse_args(argv)
    try:
        if not math.isfinite(options.reference_sd_deg) or options.reference_sd_deg < 0:
            raise ValueError("Reference standard deviation must be finite and non-negative")
        extra = tuple(tuple(p) for p in options.posture or [])
        if any(not math.isfinite(x) or abs(x) > 180 or not math.isfinite(y) or abs(y) > 90 for x, y in extra):
            raise ValueError("Custom postures require roll ±180° and pitch ±90°")
        custom = CUSTOM + extra
        if not options.no_plots:
            import importlib.util
            if importlib.util.find_spec("matplotlib") is None:
                raise ValueError("Install matplotlib for figures or run with --no-plots")
        run(options, custom)
        return 0
    except (ValueError, OSError, subprocess.CalledProcessError) as error:
        print(f"Benchmark failed: {error}", file=sys.stderr)
        return 1


def run(options, custom):
    with tempfile.TemporaryDirectory(prefix="mpu6050-topcon-") as temp:
        directory = Path(temp)
        adapter, env, firmware, compiler, flags = compile_runner(options.cxx, directory)
        overrides = json.loads(options.profile.read_text(encoding="utf-8")) if options.profile else {}
        profile = load_profile(overrides, firmware["interval_us"])
        reference_sd = options.reference_sd_deg if options.reference == "instrument" else 0
        scenarios = tuple(dict.fromkeys(options.scenario or SCENARIOS))
        label = LABEL
        replay_rows = None
        if options.replay:
            replay_rows, label = read_replay(options.replay)
            scenarios = ("replay",)
        repetitions = {s: 5 if s in {"ideal", "static"} else 1 for s in scenarios}
        config = {"firmware": firmware, "host": platform.platform(), "python": platform.python_version(),
                  "compiler": compiler, "compiler_flags": flags, "seed": options.seed,
                  "reference_model": "paired_csv" if options.replay else options.reference,
                  "reference_sd_deg": None if options.replay else reference_sd,
                  "sensor_profile": None if options.replay else asdict(profile),
                  "nominal_baseline_roll_pitch_deg": None if options.replay else BASELINE,
                  "standard_postures_deg": STANDARD, "custom_postures_deg": custom,
                  "repetitions": repetitions, "static_settle_s": 5, "static_measure_s": 2,
                  "min_pair_coverage": MIN_COVERAGE, "min_settled_seconds": MIN_SETTLED_SECONDS,
                  "replay_source": options.replay.name if options.replay else None}
        options.out.mkdir(parents=True, exist_ok=True)
        print(label, flush=True)
        with Report(options.out, label) as report:
            for scenario in scenarios:
                for rep in range(1, repetitions[scenario] + 1):
                    seed = f"{options.seed}:{scenario}:{rep}"
                    rows = (replay_rows if replay_rows is not None else
                            list(simulate(firmware, profile, scenario, seed, reference_sd, custom)))
                    print(f"{scenario} repetition {rep}/{repetitions[scenario]}", flush=True)
                    try:
                        reply, metadata = execute(adapter, env, directory, rows)
                        with reply.open(encoding="ascii", newline="") as stream:
                            report.session(scenario, rep, rows, csv.reader(stream), metadata)
                    except ValueError as error:
                        raise ValueError(f"{scenario} repetition {rep}: {error}") from error
                    if options.save_input:
                        export_replay(options.out / f"{scenario}_{rep}_input.csv", rows, label)
            summary, metrics = report.finish(config)
            if not options.no_plots:
                os.environ.setdefault("MPLCONFIGDIR", str(directory / "matplotlib"))
                from plots import save_figures
                save_figures(report, metrics)
        print(summary.encode(sys.stdout.encoding or "utf-8", errors="backslashreplace").decode(
            sys.stdout.encoding or "utf-8"))
        print(f"Reports: {options.out.resolve()}")


if __name__ == "__main__":
    sys.exit(main())
