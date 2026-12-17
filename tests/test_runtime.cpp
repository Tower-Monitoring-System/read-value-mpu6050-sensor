#include "MonitorRuntime/MonitorRuntime.h"
#include "SensorCalibration/CalibrationStore.h"
#include <cassert>
#include <cstdio>

namespace imu {
bool readCalibration(CalibrationData&) { return false; }
bool writeCalibration(const CalibrationData& data) { return data.gyroConfirmed; }
}

namespace {
using namespace monitor;
MonitorRuntime runtime;
Telemetry before;
uint32_t baselineEarly = 0, baselineLate = 0, startTest = 0, badDlpf = 0, stopTest = 0, blocked = 0;
unsigned polls = 0;

uint32_t submit(Action action, uint8_t argument = 0) {
  Command c{};
  c.action = action;
  c.argument = argument;
  const auto id = runtime.submit(c);
  assert(id);
  return id;
}

CommandReason outcome(uint32_t id) {
  const auto& receipt = before.commands[id % Telemetry::kReceipts];
  assert(receipt.id == id);
  return receipt.reason;
}

void release(unsigned n) {
  // These readers and mode commands are interleaved with the deterministic scheduler.
  // Physical Wi-Fi execution time and OS preemption are outside this mock clock.
  for (unsigned client = 0; client < (n / 250) % 4; ++client)
    if (runtime.snapshot(before)) ++polls;
  runtime.snapshot(before);
  if (n == 17) baselineEarly = submit(Action::Baseline);
  if (n == 18) assert(outcome(baselineEarly) == CommandReason::CalibrationActive);
  if (n % 217 == 0) Wire.registers[0x3a] = 0;
  if (n % 217 == 1) Wire.registers[0x3a] = 1;
  if (n > 30 && n < 2100 && n % 13 == 0) submit(Action::Select, n % imu::StageCount);
  if (n == 2100) {
    assert(before.gyroConfirmed && before.angles.ready);
    assert(before.angles.states[imu::MovingAverage] == imu::StageState::Partial);
    assert(isnan(before.angles.stages[imu::Final].roll));
    assert(before.angles.stages[imu::Final].tilt == 90);
    assert(before.missed == 0 && before.actualHz > 48);
    baselineLate = submit(Action::Baseline);
  }
  if (n == 2101) {
    assert(outcome(baselineLate) == CommandReason::BaselineStarted);
    assert(before.angles.baselineCapture.active() && !before.angles.baselineSet);
    submit(Action::Select, imu::Final);
  }
  if (n == 2102) blocked = submit(Action::Calibrate);
  if (n == 2103) {
    assert(outcome(blocked) == CommandReason::BaselineActive);
    blocked = submit(Action::StartReference);
  }
  if (n == 2104) assert(outcome(blocked) == CommandReason::BaselineActive);
  if (n == 2420) {
    assert(before.angles.baselineCapture.state == imu::BaselineState::Complete);
    assert(before.angles.baselineStages == imu::kAllStages && before.stage == imu::Final);
    Command c{};
    c.action = Action::StartReference;
    c.reference = {{NAN, 0, NAN}, 30, true};
    startTest = runtime.submit(c);
  }
  if (n == 2421) {
    assert(outcome(startTest) == CommandReason::Applied);
    badDlpf = submit(Action::Dlpf, 0);
  }
  if (n == 2422) {
    assert(outcome(badDlpf) == CommandReason::ReferenceActive);
    assert(before.reference.settings.mode == AccuracyMode::Relative);
    blocked = submit(Action::ClearBaseline);
  }
  if (n == 2423) {
    assert(outcome(blocked) == CommandReason::ReferenceActive);
    blocked = submit(Action::Baseline);
  }
  if (n == 2424) {
    assert(outcome(blocked) == CommandReason::ReferenceActive);
    submit(Action::Select, imu::Raw);
  }
  if (n == 2720) stopTest = submit(Action::CancelReference);
  if (n == 2721) {
    assert(outcome(stopTest) == CommandReason::Applied);
    assert(before.reference.state == ReferenceState::Stopped && before.referenceAxes[imu::Final][2].count > 0);
    assert(before.stage == imu::Raw && before.reference.stage == imu::Final && before.reference.dlpf == 4);
    assert(before.referenceAxes[imu::Final][0].count == 0);
    assert(before.referenceAxes[imu::Final][1].rmse == 0);
    assert(before.reference.baseline.valid == imu::kAllStages);
    assert(isnan(before.referenceAxes[imu::Final][2].mae));
    for (const auto& stage : before.referenceAxes) assert(stage[2].count == before.referenceAxes[imu::Final][2].count);
  }
  if (n == 2730) Wire.available = false;
  if (n == 2735) {
    assert(!imu::stageHasData(before.angles.states[imu::Raw]));
    assert(!before.connected && before.gyroConfirmed);
    Wire.available = true;
  }
  if (n == 2805) {
    assert(before.gyroConfirmed && before.connected && before.angles.ready);
    assert(before.i2cErrors >= 3 && before.missed == 0 && polls > 1000);
    mock::clockMs += 45;
  }
  if (n == 2806) {
    assert(before.skippedSlots == 2 && before.missed >= 2);
    assert(before.startupFrames > 0 && before.notReadyFrames > 0 && before.i2cFailedFrames == 3);
  }
  if (n == 2820) submit(Action::Calibrate);
  if (n == 4860) {
    assert(before.gyroConfirmed && before.angles.ready);
    assert(before.angles.baselineStages == imu::kAccelStages);
    submit(Action::Select, imu::Final);
  }
  if (n == 4861) {
    Command c{};
    c.action = Action::StartReference;
    c.reference = {{NAN, 90, NAN}, 30, true};
    c.reference.mode = AccuracyMode::Relative;
    blocked = runtime.submit(c);
  }
  if (n == 4862) {
    assert(outcome(blocked) == CommandReason::ReferenceBaselineUnavailable);
    Command c{};
    c.action = Action::StartReference;
    c.reference = {{NAN, 90, NAN}, 30, true};
    c.reference.mode = AccuracyMode::Absolute;
    startTest = runtime.submit(c);
  }
  if (n == 4863) {
    assert(outcome(startTest) == CommandReason::Applied);
    assert(before.reference.settings.mode == AccuracyMode::Absolute && before.reference.baseline.valid == imu::kAccelStages);
    throw mock::EndSimulation{};
  }
}
} // namespace

int main() {
  Wire.registers[0x75] = 0x68;
  Wire.registers[0x3a] = 1;
  Wire.registers[0x3b] = 0xc0; // Ax = -1 g, so roll is undefined and spatial inclination is 90°.
  assert(runtime.begin());
  mock::onRelease = release;
  try {
    mock::samplingTask(mock::context);
  } catch (const mock::EndSimulation&) {
    std::puts("Runtime integration passed: calibration, control reasons, capture, recovery, and 0-3 simulated readers");
  }
}
