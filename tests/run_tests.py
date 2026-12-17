"""Build and run the portable DSP tests with a native GCC or Clang toolchain."""
import argparse
from pathlib import Path
import os
import subprocess
import tempfile


def main():
    root = Path(__file__).resolve().parents[1]
    source = root / "src"
    parser = argparse.ArgumentParser()
    parser.add_argument("--cxx", default=os.environ.get("CXX", "g++"))
    parser.add_argument("--replay", type=Path)
    parser.add_argument("--benchmark", nargs="?", type=Path, const=source, metavar="SOURCE",
                        help="run the same benchmark against current or alternate src directory")
    options = parser.parse_args()

    modules = (
        "ComplementaryFilter", "KalmanFilter", "MovingAverageFilter",
        "InclinationPipeline", "SensorCalibration", "SignalStatistics",
        "TiltCalculator",
    )
    env = os.environ.copy()
    compiler_dir = str(Path(options.cxx).parent)
    env["PATH"] = os.pathsep.join([compiler_dir, env["PATH"]])
    with tempfile.TemporaryDirectory(prefix="mpu6050-tests-") as directory:
        executable = Path(directory) / ("test_dsp.exe" if os.name == "nt" else "test_dsp")
        if options.benchmark:
            source = options.benchmark.resolve()
            subprocess.run([
                options.cxx, "-std=c++17", "-O2", "-Wall", "-Wextra", "-Wpedantic", "-Werror",
                "-I", source, root / "tests" / "benchmark_filters.cpp",
                *(source / module / (module + ".cpp") for module in modules),
                "-o", executable,
            ], check=True, env=env)
            subprocess.run([executable], check=True, env=env)
            return
        subprocess.run([
            options.cxx, "-std=c++17", "-O2", "-Wall", "-Wextra", "-Wpedantic", "-Werror",
            "-I", source, root / "tests" / "test_dsp.cpp",
            *(source / module / (module + ".cpp") for module in modules),
            source / "MonitorRuntime" / "ReferenceCapture.cpp",
            "-o", executable,
        ], check=True, env=env)
        subprocess.run([executable, *([options.replay] if options.replay else [])], check=True, env=env)
        driver_test = executable.with_name("driver_" + executable.name)
        subprocess.run([
            options.cxx, "-std=c++17", "-O2", "-Wall", "-Wextra", "-Wpedantic", "-Werror",
            "-I", root / "tests" / "mock", "-I", source, root / "tests" / "test_driver.cpp",
            source / "MPU6050Driver" / "MPU6050Driver.cpp", "-o", driver_test,
        ], check=True, env=env)
        subprocess.run([driver_test], check=True, env=env)
        runtime_test = executable.with_name("runtime_" + executable.name)
        subprocess.run([
            options.cxx, "-std=c++17", "-O2", "-Wall", "-Wextra", "-Wpedantic", "-Werror",
            "-I", root / "tests" / "mock", "-I", source, root / "tests" / "test_runtime.cpp",
            source / "MonitorRuntime" / "MonitorRuntime.cpp", source / "MonitorRuntime" / "ReferenceCapture.cpp",
            source / "MPU6050Driver" / "MPU6050Driver.cpp",
            *(source / module / (module + ".cpp") for module in modules),
            "-o", runtime_test,
        ], check=True, env=env)
        subprocess.run([runtime_test], check=True, env=env)


if __name__ == "__main__":
    main()
