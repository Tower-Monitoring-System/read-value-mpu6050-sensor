"""Build and run the portable DSP tests with a native GCC or Clang toolchain."""
import argparse
from pathlib import Path
import os
import subprocess
import tempfile


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--cxx", default=os.environ.get("CXX", "g++"))
    parser.add_argument("--replay", type=Path)
    options = parser.parse_args()

    root = Path(__file__).resolve().parents[1]
    source = root / "src"
    modules = (
        "ComplementaryFilter", "KalmanFilter", "MovingAverageFilter", "MedianFilter",
        "InclinationPipeline", "SensorCalibration", "SignalStatistics",
        "TemperatureCompensation", "TiltCalculator",
    )
    env = os.environ.copy()
    compiler_dir = str(Path(options.cxx).parent)
    env["PATH"] = os.pathsep.join([compiler_dir, env["PATH"]])
    with tempfile.TemporaryDirectory(prefix="mpu6050-tests-") as directory:
        executable = Path(directory) / ("test_dsp.exe" if os.name == "nt" else "test_dsp")
        subprocess.run([
            options.cxx, "-std=c++17", "-O2", "-Wall", "-Wextra", "-Wpedantic", "-Werror",
            "-I", source, root / "tests" / "test_dsp.cpp",
            *(source / module / (module + ".cpp") for module in modules),
            "-o", executable,
        ], check=True, env=env)
        subprocess.run([executable, *([options.replay] if options.replay else [])], check=True, env=env)


if __name__ == "__main__":
    main()
