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
uint32_t baselineEarly = 0, baselineLate = 0, startTest = 0, badDlpf = 0, stopTest = 0;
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
  if (n == 18) assert(outcome(baselineEarly) == CommandReason::BaselineMoving);
  if (n == 30) baselineEarly = submit(Action::Baseline);
  if (n == 31) {
    assert(outcome(baselineEarly) == CommandReason::BaselineConfirmation);
    baselineEarly = submit(Action::BaselineAccel);
  }
  if (n == 32) {
    assert(outcome(baselineEarly) == CommandReason::Applied);
    assert(before.angles.baselineFallback && before.angles.baselineSource == imu::Calibrated);
  }
  if (n % 217 == 0) Wire.registers[0x3a] = 0;
  if (n % 217 == 1) Wire.registers[0x3a] = 1;
  if (n > 30 && n < 2100 && n % 13 == 0) submit(Action::Select, n % imu::StageCount);
  if (n == 2100) {
    assert(before.gyroConfirmed && before.angles.ready);
    assert(before.angles.states[imu::MovingAverage] == imu::StageState::Ready);
    assert(before.missed == 0 && before.actualHz > 48);
    baselineLate = submit(Action::Baseline);
  }
  if (n == 2101) {
    assert(outcome(baselineLate) == CommandReason::Applied && before.angles.baselineSet);
    submit(Action::Select, imu::Final);
  }
  if (n == 2102) {
    Command c{};
    c.action = Action::StartReference;
    c.reference = {{0, 0, NAN}, 30, true};
    startTest = runtime.submit(c);
  }
  if (n == 2103) {
    assert(outcome(startTest) == CommandReason::Applied);
    badDlpf = submit(Action::Dlpf, 0);
  }
  if (n == 2104) {
    assert(outcome(badDlpf) == CommandReason::ReferenceActive);
    submit(Action::Select, imu::Raw);
  }
  if (n == 2380) stopTest = submit(Action::CancelReference);
  if (n == 2381) {
    assert(outcome(stopTest) == CommandReason::Applied);
    assert(before.reference.state == ReferenceState::Stopped && before.referenceAxes[imu::Final][2].count > 0);
    assert(before.stage == imu::Raw && before.reference.stage == imu::Final && before.reference.dlpf == 4);
    assert(before.referenceAxes[imu::Final][2].rmse == 0);
    for (const auto& stage : before.referenceAxes) assert(stage[2].count == before.referenceAxes[imu::Final][2].count);
  }
  if (n == 2390) Wire.available = false;
  if (n == 2395) {
    assert(!imu::stageHasData(before.angles.states[imu::Raw]));
    assert(!before.connected && before.gyroConfirmed);
    Wire.available = true;
  }
  if (n == 2465) {
    assert(before.gyroConfirmed && before.connected && before.angles.ready);
    assert(before.i2cErrors >= 3 && before.missed == 0 && polls > 1000);
    mock::clockMs += 45;
  }
  if (n == 2466) {
    assert(before.skippedSlots == 2 && before.missed >= 2);
    assert(before.startupFrames > 0 && before.notReadyFrames > 0 && before.i2cFailedFrames == 3);
    throw mock::EndSimulation{};
  }
}
} // namespace

int main() {
  Wire.registers[0x75] = 0x68;
  Wire.registers[0x3a] = 1;
  Wire.registers[0x3f] = 0x40;
  assert(runtime.begin());
  mock::onRelease = release;
  try {
    mock::samplingTask(mock::context);
  } catch (const mock::EndSimulation&) {
    std::puts("Runtime integration passed: calibration, control reasons, capture, recovery, and 0-3 simulated readers");
  }
}
