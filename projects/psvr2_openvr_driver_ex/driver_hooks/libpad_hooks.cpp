#include "libpad_hooks.h"
#include "ir_tracker_hooks.h"

#include "hmd_driver_loader.h"
#include "math_helpers.h"
#include "sense_controller.h"
#include "util.h"

#include "utils/driver_settings.h"
#include "utils/hook_lib.h"

#include <cmath>
#include <cstdint>
#include <hidsdi.h>
#include <hidpi.h>

namespace psvr2_toolkit {

#pragma pack(push, 1)
struct ProcessedControllerState {
  uint64_t hostReceiveTime;
  uint8_t sequenceNumber;
  uint8_t triggerFeedbackMode;
  uint8_t unknown0x0A[10];
  uint32_t buttons;
  uint8_t leftStickX;
  uint8_t leftStickY;
  uint8_t rightStickX;
  uint8_t rightStickY;
  uint8_t leftTrigger;
  uint8_t rightTrigger;
  uint16_t unknown0x1E;
  uint32_t sensorTimestamp;
  uint8_t maybeTouchData;
  uint8_t unknown0x25;
  int16_t angularVelocityX;
  int16_t angularVelocityZ;
  int16_t angularVelocityY;
  int16_t accelerometerX;
  int16_t accelerometerY;
  int16_t accelerometerZ;
  uint8_t unknown0x32[0x0C];
  uint8_t leftTriggerFeedback;
  uint8_t rightTriggerFeedback;
  uint8_t triggerFeedbackLoc;
  uint8_t unknown0x41[0x1B];
  uint8_t isLeftController;
  uint8_t proximityBits;
  uint8_t triggerProximityAnalog;
  uint8_t gripProximityAnalog;
  uint32_t deviceTimestamp;
  uint32_t loopbackTimestamp;
  uint8_t leftBattery;
  uint8_t rightBattery;
  uint8_t padding[6];
};
#pragma pack(pop)
static_assert(sizeof(ProcessedControllerState) == 0x70, "Size of ProcessedControllerState is not 0x70 bytes!");

struct HidDeviceDescriptor {
  uint32_t unknown1[2];
  int32_t padHandle;
  uint32_t unknown2;
  HANDLE controllerFileHandle;
};

enum class CommandType : uint8_t {
  SET_SYNC_PHASE = 1,
  SET_LEDS_IMMEDIATE = 2,
  ADJUST_FRAME_CYCLE = 3,
  ADJUST_BASE_TIME = 4,
  ADJUST_TIME_AND_CYCLE = 5,
  SYSTEM_CONTROL = 7
};

#pragma pack(push, 1)
struct SetSyncPhasePayload {
  uint8_t phase;
  uint8_t period;
  uint8_t leds[4];
  union {
    uint32_t frameCycle;
    int32_t offset;
  };
};

struct SetLedsPayload {
  uint8_t leds[4];
};

struct AdjustFrameCyclePayload {
  float adjustmentFactor;
};

struct AdjustBaseTimePayload {
  int32_t offset;
};

struct AdjustTimeAndCyclePayload {
  float adjustmentFactor;
  int32_t offset;
};

struct SystemControlPayload {
  uint8_t subCommand;
  uint8_t subCommandPayload;
};

struct LedCommand {
  CommandType type;

  union Payload {
    SetSyncPhasePayload syncPhase;
    SetLedsPayload setLeds;
    AdjustFrameCyclePayload adjustCycle;
    AdjustBaseTimePayload adjustTime;
    AdjustTimeAndCyclePayload adjustTimeAndCycle;
    SystemControlPayload sysControl;
  } payload;
};
#pragma pack(pop)

const int32_t k_libpadDeviceTypeSenseLeft = 3;
const int32_t k_libpadDeviceTypeSenseRight = 4;

const int32_t k_driverDeviceTypeHmd = 0;
const int32_t k_driverDeviceTypeSenseLeft = 2;
const int32_t k_driverDeviceTypeSenseRight = 1;

const int32_t k_defaultInitialPhasePeriod = 32;
const int32_t k_longerInitialPhasePeriod = 42;
const int32_t k_bgPhasePeriod = 20;
const int32_t k_stablePhasePeriod = 9;

static int32_t g_prescanPhasePeriod = k_defaultInitialPhasePeriod;
static int32_t g_broadPhasePeriod = k_defaultInitialPhasePeriod;
static int32_t g_bgPhasePeriod = k_bgPhasePeriod;
static int32_t g_stablePhasePeriod = k_stablePhasePeriod;

static uint8_t *g_p_activeParamCtrlIdx = nullptr;
static float *g_p_oneSubGridTimeUs = nullptr;
static int32_t *g_p_prescanTimeUs = nullptr;
static int32_t *g_p_broadTimeUs = nullptr;
static int32_t *g_p_bgTimeUs = nullptr;
static int32_t *g_p_stableTimeUs = nullptr;

static uint8_t *g_p_stablePeriod = nullptr;
static uint8_t *g_p_bgPeriod = nullptr;
static uint8_t *g_p_broadPeriod = nullptr;
static uint8_t *g_p_prescanPeriod = nullptr;

static int32_t *g_p_broadToBgOffsetUs = nullptr;
static int32_t *g_p_stableToBgOffsetUs = nullptr;
static int32_t *g_p_bgToStableOffsetUs = nullptr;
static int32_t g_prescanToBroadOffsetUs = 0;

static void (*g_fn_ctrlTypeParamsLoad)(void *trackerCtx, uint8_t ctrlType) = nullptr;
static void ctrlTypeParamsLoadHook(void *trackerCtx, uint8_t ctrlType) {
  uint8_t prevActiveCtrl = *g_p_activeParamCtrlIdx;
  g_fn_ctrlTypeParamsLoad(trackerCtx, ctrlType);

  // CtrlTypeParamsLoad only writes when transitioning from 2 (unloaded) to a controller index.
  if (prevActiveCtrl != 2 || *g_p_activeParamCtrlIdx == 2) {
    return;
  }

  if (DriverSettings::GetBool(STEAMVR_SETTINGS_USE_LONGER_INITIAL_LED_PERIODS, SETTING_USE_LONGER_INITIAL_LED_PERIODS_DEFAULT_VALUE)) {
    g_prescanPhasePeriod = k_longerInitialPhasePeriod;
    g_broadPhasePeriod = k_longerInitialPhasePeriod;
  } else {
    g_prescanPhasePeriod = k_defaultInitialPhasePeriod;
    g_broadPhasePeriod = k_defaultInitialPhasePeriod;
  }
  g_bgPhasePeriod = k_bgPhasePeriod;
  g_stablePhasePeriod = k_stablePhasePeriod;

  float subGridUs = *g_p_oneSubGridTimeUs;

  int32_t prescanTimeUs = static_cast<int32_t>(std::lround(static_cast<float>(g_prescanPhasePeriod) * subGridUs));
  int32_t broadTimeUs = static_cast<int32_t>(std::lround(static_cast<float>(g_broadPhasePeriod) * subGridUs));
  int32_t bgTimeUs = static_cast<int32_t>(std::lround(static_cast<float>(g_bgPhasePeriod) * subGridUs));
  int32_t stableTimeUs = static_cast<int32_t>(std::lround(static_cast<float>(g_stablePhasePeriod) * subGridUs));

  *g_p_prescanTimeUs = prescanTimeUs;
  *g_p_broadTimeUs = broadTimeUs;
  *g_p_bgTimeUs = bgTimeUs;
  *g_p_stableTimeUs = stableTimeUs;

  *g_p_prescanPeriod = static_cast<uint8_t>(g_prescanPhasePeriod);
  *g_p_broadPeriod = static_cast<uint8_t>(g_broadPhasePeriod);
  *g_p_bgPeriod = static_cast<uint8_t>(g_bgPhasePeriod);
  *g_p_stablePeriod = static_cast<uint8_t>(g_stablePhasePeriod);

  // PRESCAN centers itself at prescanPeriod/2. For PRESCAN to BROAD, we want to be at the center of the
  // usable BROAD sub-grid slots (t=11 to broadPeriod-1) for the best chances for correction in both directions.
  // BROAD will then get to to its target sub-grid slot t=21 before going to BG.
  float broadCenterSubGrids = (11.0f + static_cast<float>(g_broadPhasePeriod - 1)) * 0.5f;
  int32_t broadCenterUs = static_cast<int32_t>(std::lround(broadCenterSubGrids * subGridUs));
  
  // The "center" of BG is always at sub-grid slot t=15, regardless of the BG period we send.
  int32_t stockBgHalfUs = static_cast<int32_t>(std::lround(15.0f * subGridUs));
  int32_t stableHalfUs = stableTimeUs / 2;

  g_prescanToBroadOffsetUs = (prescanTimeUs / 2) - broadCenterUs;
  *g_p_broadToBgOffsetUs = static_cast<int32_t>(subGridUs * 4.0f * 5.0f + subGridUs) - stockBgHalfUs;
  *g_p_bgToStableOffsetUs = stockBgHalfUs - stableHalfUs;
  *g_p_stableToBgOffsetUs = stableHalfUs - stockBgHalfUs;
  
  Util::DriverLog("Applied LED phase periods (subGrid={}us): PRESCAN={} ({}us), BROAD={} ({}us), BG={} ({}us), STABLE={} ({}us) | offsets: "
                  "PRESCAN->BROAD={}us, BROAD->BG={}us, BG->STABLE={}us, STABLE->BG={}us",
                  subGridUs, g_prescanPhasePeriod, prescanTimeUs, g_broadPhasePeriod, broadTimeUs, g_bgPhasePeriod, bgTimeUs, g_stablePhasePeriod,
                  stableTimeUs, g_prescanToBroadOffsetUs, *g_p_broadToBgOffsetUs, *g_p_bgToStableOffsetUs, *g_p_stableToBgOffsetUs);
}

enum class CalibrationState {
  Idle = -1,
  Start,
  FindInitialOnPoint,
  BinarySearchLeftEdge,
  BinarySearchRightEdge,
  ConfirmLeftEdgeOuter,
  ConfirmLeftEdgeInner,
  ConfirmRightEdgeOuter,
  ConfirmRightEdgeInner,
  Finalize
};

struct ControllerContext {
  CalibrationState state = CalibrationState::Idle;
  int32_t thresholdLedCount = 0;
  uint64_t syncStartTime = 0;
  uint64_t lastSync = 0;
  uint64_t lastSyncFrame = 0;
  int32_t searchLowerBound = 0;
  int32_t searchUpperBound = 16666;
  int32_t leftEdge = 0;
  int32_t rightEdge = 0;

  int32_t tunedCycle = 16683350; // 59.94hz. When we hit STABLE, we'll replace this.
};
static ControllerContext controllerCtx[2];

uint32_t libpad_hostToDeviceHook(LibpadTimeSync *timeSync, uint32_t host, uint32_t *outDevice) {
  SenseController &senseController = SenseController::GetControllerByIsLeft(timeSync->isLeft);

  uint64_t calculatedTimestamp = static_cast<uint64_t>(host) + static_cast<uint64_t>(senseController.GetTimestampOffset());

  *outDevice = static_cast<uint32_t>(calculatedTimestamp % k_unDeviceTimestampModulus);

  return 0;
}

uint32_t libpad_deviceToHostHook(LibpadTimeSync *timeSync, uint32_t device, void *outHost) {
  SenseController &senseController = SenseController::GetControllerByIsLeft(timeSync->isLeft);

  uint64_t currentTime = GetMicroseconds();

  // Translate the device timestamp back to the host's 64-bit time domain.
  uint32_t hostTime =
      (static_cast<uint32_t>(device) - static_cast<uint32_t>(senseController.GetTimestampOffset()) + k_unDeviceTimestampModulus) % k_unDeviceTimestampModulus;

  int32_t difference = GetWraparoundDifference(hostTime, static_cast<uint32_t>(currentTime));

  if (outHost) {
    *reinterpret_cast<uint64_t *>(outHost) = currentTime + difference;
  }

  return 0;
}

void (*libpad_SetSyncLedCommand)(LibpadTimeSync *timeSync, LibpadLedSync *ledSync, LedCommand *ledCommand, uint8_t commandSize, bool isLeft) = nullptr;
void libpad_SetSyncLedCommandHook(LibpadTimeSync *timeSync, LibpadLedSync *ledSync, LedCommand *ledCommand, uint8_t commandSize, bool isLeft) {
  static std::mutex ledCommandMutex;
  std::scoped_lock lock(ledCommandMutex);

  int32_t controller = isLeft ? 1 : 0;
  if (controllerCtx[controller].state != CalibrationState::Idle) {
    // Don't allow the driver to issue LED commands while calibrating.
    return;
  }

  switch (ledCommand->type) {
  case CommandType::SET_SYNC_PHASE:
    if (ledCommand->payload.syncPhase.phase == LedPhase::BROAD && ledSync->phase == LedPhase::PRESCAN) {
      // CtrlTrackingSetState hardcodes offset=0 for PRESCAN to BROAD
      ledCommand->payload.syncPhase.offset += g_prescanToBroadOffsetUs;
    } else if (ledCommand->payload.syncPhase.phase == LedPhase::STABLE) {
      // Store the new tuned frequency to make it so we work less on future led syncs.
      controllerCtx[controller].tunedCycle = ledSync->frameCycle;
    }

    if (ledCommand->payload.syncPhase.phase == LedPhase::PRESCAN) {
      ledCommand->payload.syncPhase.frameCycle = controllerCtx[controller].tunedCycle;
      Util::DriverLog("SET_SYNC_PHASE: phase={}, period={}, frameCycle={}, leds=[{},{},{},{}] {}", ledCommand->payload.syncPhase.phase,
                      ledCommand->payload.syncPhase.period, ledCommand->payload.syncPhase.frameCycle, ledCommand->payload.syncPhase.leds[0],
                      ledCommand->payload.syncPhase.leds[1], ledCommand->payload.syncPhase.leds[2], ledCommand->payload.syncPhase.leds[3], commandSize);
    } else {
      Util::DriverLog("SET_SYNC_PHASE: phase={}, period={}, offset={}, leds=[{},{},{},{}] {}", ledCommand->payload.syncPhase.phase,
                      ledCommand->payload.syncPhase.period, ledCommand->payload.syncPhase.offset, ledCommand->payload.syncPhase.leds[0],
                      ledCommand->payload.syncPhase.leds[1], ledCommand->payload.syncPhase.leds[2], ledCommand->payload.syncPhase.leds[3], commandSize);
    }

    break;
  case CommandType::SET_LEDS_IMMEDIATE:
    Util::DriverLog("SET_LEDS_IMMEDIATE: leds=[{},{},{},{}]", ledCommand->payload.setLeds.leds[0], ledCommand->payload.setLeds.leds[1],
                    ledCommand->payload.setLeds.leds[2], ledCommand->payload.setLeds.leds[3]);
    break;
  case CommandType::ADJUST_FRAME_CYCLE:
    Util::DriverLog("ADJUST_FRAME_CYCLE: adjustmentFactor={}", ledCommand->payload.adjustCycle.adjustmentFactor);
    break;
  case CommandType::ADJUST_BASE_TIME:
    Util::DriverLog("ADJUST_BASE_TIME: offset={}", ledCommand->payload.adjustTime.offset);
    break;
  case CommandType::ADJUST_TIME_AND_CYCLE:
    Util::DriverLog("ADJUST_TIME_AND_CYCLE: adjustmentFactor={}, offset={}, ledsync.frameCycle={}", ledCommand->payload.adjustTimeAndCycle.adjustmentFactor,
                    ledCommand->payload.adjustTimeAndCycle.offset, ledSync->frameCycle);
    break;
  case CommandType::SYSTEM_CONTROL:
    Util::DriverLog("SYSTEM_CONTROL: subCommand={}, subCommandPayload={}", ledCommand->payload.sysControl.subCommand,
                    ledCommand->payload.sysControl.subCommandPayload);
    break;
  default:
    break;
  }

  libpad_SetSyncLedCommand(timeSync, ledSync, ledCommand, commandSize, isLeft);
}

void (*libpad_SetSyncLedBaseTime)(LibpadTimeSync *timeSync, LibpadLedSync *ledSync) = nullptr;
void libpad_SetSyncLedBaseTimeHook(LibpadTimeSync *timeSync, LibpadLedSync *ledSync) {
  static std::mutex ledSyncMutex;
  std::scoped_lock lock(ledSyncMutex);

  int32_t controller = timeSync->isLeft ? 1 : 0;
  char controllerChar = timeSync->isLeft ? 'L' : 'R';
  uint64_t lastTrackedTimestamp;

  SenseController &senseController = SenseController::GetControllerByIsLeft(timeSync->isLeft);

  senseController.SetLibpadSyncs(timeSync, ledSync);

  int32_t latencyOffset = senseController.GetLatencyOffset();
  size_t hasTimeOffset = senseController.GetHasTimestampOffset();
  bool isTracking = senseController.GetTrackingState(lastTrackedTimestamp);

  ControllerContext &ctx = controllerCtx[controller];

  auto resetCalibration = [&]() {
    senseController.SetLatencyOffset(-1);
    ctx.state = CalibrationState::Start;
    ctx.syncStartTime = GetMicroseconds();
    ctx.lastSyncFrame = IrTrackerHooks::g_opticalFrameIndex[controller];
    ctx.searchLowerBound = 0;
    ctx.searchUpperBound = 16666;
    Util::DriverLog("[{}] Latency calibration has been reset.", controllerChar);
  };

  int32_t currentLedCount = IrTrackerHooks::g_controllerLedCount[controller];

  // TODO: calibration should be triggered via IPC
  static bool f9Pressed = false;
  if (GetAsyncKeyState(VK_F9) & 0x8000) {
    if (!f9Pressed) {
      controllerCtx[0].state = CalibrationState::Idle;
      controllerCtx[1].state = CalibrationState::Idle;
      SenseController::GetLeftController().SetLatencyOffset(-1);
      SenseController::GetRightController().SetLatencyOffset(-1);
      f9Pressed = true;
    }
  } else {
    f9Pressed = false;
  }

  if (!senseController.IsConnected()) {
    if (ctx.state != CalibrationState::Idle) {
      resetCalibration();
      ctx.state = CalibrationState::Idle;
      Util::DriverLog("[{}] Controller disconnected, stopping latency calibration.", controllerChar);
    }
  }

  if (hasTimeOffset && latencyOffset == -1 && ctx.state == CalibrationState::Idle) {
    ctx.state = CalibrationState::Start;
    senseController.SetLatencyOffset(0);
    ctx.syncStartTime = GetMicroseconds();
    ctx.lastSyncFrame = IrTrackerHooks::g_opticalFrameIndex[controller];
  }

  if (ctx.state != CalibrationState::Idle && GetMicroseconds() - ctx.syncStartTime > 300000) {
    // Force to PRESCAN phase while calibrating.
    ledSync->phase = PRESCAN;
    ledSync->period = static_cast<uint8_t>(k_defaultInitialPhasePeriod);

    int32_t fullWindow = (ledSync->oneSubGridTime * static_cast<int32_t>(ledSync->period)) + ledSync->camExposure;

    if (IrTrackerHooks::g_opticalFrameIndex[controller] - ctx.lastSyncFrame >= 4) {
      int32_t newLatencyOffset = 0;

      switch (ctx.state) {
      case CalibrationState::Idle:
        break;

      case CalibrationState::Start:
        ctx.thresholdLedCount = currentLedCount + 3;
        ctx.state = CalibrationState::FindInitialOnPoint;
        break;

      case CalibrationState::FindInitialOnPoint: {
        newLatencyOffset = latencyOffset + fullWindow;

        if (currentLedCount > ctx.thresholdLedCount) { // LEDs are on, we found a point
          ctx.searchUpperBound = latencyOffset;
          ctx.searchLowerBound = latencyOffset - fullWindow;
          Util::DriverLog("[{}] Found initial on point at {}. Searching for left edge.", controllerChar, latencyOffset);
          ctx.state = CalibrationState::BinarySearchLeftEdge;

        } else { // LEDs are off
          senseController.SetLatencyOffset(newLatencyOffset);
          ctx.searchLowerBound = newLatencyOffset;
          if (ctx.searchUpperBound - ctx.searchLowerBound < fullWindow / 2) {
            Util::DriverLog("[{}] Could not find an initial on point.", controllerChar);
            resetCalibration();
          }
          break;
        }

        [[fallthrough]];
      }

      case CalibrationState::BinarySearchLeftEdge: {
        if (currentLedCount > ctx.thresholdLedCount) { // LEDs are on
          ctx.searchUpperBound = latencyOffset;
        } else { // LEDs are off
          ctx.searchLowerBound = latencyOffset;
        }

        newLatencyOffset = (ctx.searchLowerBound + ctx.searchUpperBound) / 2;

        if (ctx.searchUpperBound - ctx.searchLowerBound < 25) {
          ctx.leftEdge = newLatencyOffset;
          Util::DriverLog("[{}] Found left edge at {}", controllerChar, ctx.leftEdge);
          ctx.searchLowerBound = ctx.leftEdge + static_cast<int32_t>(fullWindow * 0.9);
          ctx.searchUpperBound = ctx.leftEdge + static_cast<int32_t>(fullWindow * 1.1);
          ctx.state = CalibrationState::BinarySearchRightEdge;
        } else {
          senseController.SetLatencyOffset(newLatencyOffset);
          break;
        }

        break;
      }

      case CalibrationState::BinarySearchRightEdge: {
        if (currentLedCount > ctx.thresholdLedCount) { // LEDs are on
          ctx.searchLowerBound = latencyOffset;
        } else { // LEDs are off
          ctx.searchUpperBound = latencyOffset;
        }

        newLatencyOffset = (ctx.searchLowerBound + ctx.searchUpperBound) / 2;

        if (ctx.searchUpperBound - ctx.searchLowerBound < 25) {
          ctx.rightEdge = newLatencyOffset;
          Util::DriverLog("[{}] Found right edge at {}", controllerChar, ctx.rightEdge);
          ctx.state = CalibrationState::ConfirmLeftEdgeOuter;
          senseController.SetLatencyOffset(ctx.leftEdge - 50);
        } else {
          senseController.SetLatencyOffset(newLatencyOffset);
        }

        break;
      }

      case CalibrationState::ConfirmLeftEdgeOuter:
        if (currentLedCount > ctx.thresholdLedCount) { // Should be off
          Util::DriverLog("[{}] Left edge confirmation failed (outer).", controllerChar);
          resetCalibration();
          break;
        }
        Util::DriverLog("[{}] Left edge confirmation passed (outer).", controllerChar);
        ctx.state = CalibrationState::ConfirmLeftEdgeInner;
        senseController.SetLatencyOffset(ctx.leftEdge + 50);
        break;

      case CalibrationState::ConfirmLeftEdgeInner:
        if (currentLedCount <= ctx.thresholdLedCount) { // Should be on
          Util::DriverLog("[{}] Left edge confirmation failed (inner).", controllerChar);
          resetCalibration();
          break;
        }
        Util::DriverLog("[{}] Left edge confirmation passed (inner).", controllerChar);
        ctx.state = CalibrationState::ConfirmRightEdgeOuter;
        senseController.SetLatencyOffset(ctx.rightEdge + 50);
        break;

      case CalibrationState::ConfirmRightEdgeOuter:
        if (currentLedCount > ctx.thresholdLedCount) { // Should be off
          Util::DriverLog("[{}] Right edge confirmation failed (outer).", controllerChar);
          resetCalibration();
          break;
        }
        Util::DriverLog("[{}] Right edge confirmation passed (outer).", controllerChar);
        senseController.SetLatencyOffset(ctx.rightEdge - 50);
        ctx.state = CalibrationState::ConfirmRightEdgeInner;
        break;

      case CalibrationState::ConfirmRightEdgeInner:
        if (currentLedCount <= ctx.thresholdLedCount) { // Should be on
          Util::DriverLog("[{}] Right edge confirmation failed (inner).", controllerChar);
          resetCalibration();
          break;
        }
        Util::DriverLog("[{}] Right edge confirmation passed (inner).", controllerChar);
        ctx.state = CalibrationState::Finalize;
        [[fallthrough]];

      case CalibrationState::Finalize:
        ctx.state = CalibrationState::Idle;

        int32_t finalOffset = ctx.leftEdge + (ctx.rightEdge - ctx.leftEdge) / 2;

        senseController.SetLatencyOffset(finalOffset);

        Util::DriverLog("[{}] Final latency offset: {} microseconds. LED on time: actual: {} expected: {}", controllerChar, finalOffset,
                        ctx.rightEdge - ctx.leftEdge, fullWindow);

        {
          LibpadTimeSync *controllerTimeSync;
          LibpadLedSync *controllerLedSync;

          senseController.GetLibpadSyncs(controllerTimeSync, controllerLedSync);

          if (controllerTimeSync != nullptr && controllerLedSync != nullptr) {
            LedCommand command = {};
            command.type = CommandType::SET_SYNC_PHASE;
            command.payload.syncPhase.phase = PRESCAN;
            command.payload.syncPhase.period = static_cast<uint8_t>(k_defaultInitialPhasePeriod);
            memset(command.payload.syncPhase.leds, 0xFF, sizeof(command.payload.syncPhase.leds));

            libpad_SetSyncLedCommand(controllerTimeSync, controllerLedSync, &command,
                                     sizeof(command.type) + sizeof(command.payload.syncPhase) - sizeof(command.payload.syncPhase.frameCycle),
                                     senseController.isLeft);

            SenseController::g_ShouldResetLEDTrackingInTicks = 20;
          }
        }
        break;
      }

      if (ctx.state != CalibrationState::Idle) {
        LedCommand command = {};
        command.type = CommandType::SET_SYNC_PHASE;
        command.payload.syncPhase.phase = PRESCAN;
        command.payload.syncPhase.period = static_cast<uint8_t>(k_defaultInitialPhasePeriod);
        memset(command.payload.syncPhase.leds, 0xFF, sizeof(command.payload.syncPhase.leds));

        libpad_SetSyncLedCommand(timeSync, ledSync, &command,
                                 sizeof(command.type) + sizeof(command.payload.syncPhase) - sizeof(command.payload.syncPhase.frameCycle), timeSync->isLeft);

        Util::DriverLog("[{}] Latency Offset is currently at {} microseconds. Current LED count: {} Threshold: {} Step: {}", controllerChar,
                        senseController.GetLatencyOffset(), currentLedCount, ctx.thresholdLedCount, (int)ctx.state);

        ctx.lastSync = GetMicroseconds();
        ctx.lastSyncFrame = IrTrackerHooks::g_opticalFrameIndex[controller];
      }
    }
  } else if (ctx.state != CalibrationState::Idle) {
    // Ensure LEDs are off before we start calibration
    ledSync->phase = LED_ALL_OFF;
    ledSync->seq++;

    // Set threshold LED count.
    // Also add a small margin of error.
    if (ctx.state == CalibrationState::Start) {
      ctx.thresholdLedCount = currentLedCount + 3;
    }
  } else if (GetMicroseconds() - ctx.lastSync < 500000) {
    // If we haven't tracked in the last half of a second, reset the calibration.
    if (!isTracking && static_cast<int64_t>(GetMicroseconds() - lastTrackedTimestamp) > 500000) {
      Util::DriverLog("[{}] Reset latency calibration due to controller not tracking. {}", controllerChar,
                      static_cast<int64_t>(GetMicroseconds() - lastTrackedTimestamp));
      resetCalibration();
    }
  }

  senseController.SetCalibrating(ctx.state != CalibrationState::Idle);

  // This call uses libpad_hostToDevice, which will factor in the updated latencyOffset.
  libpad_SetSyncLedBaseTime(timeSync, ledSync);
}

void (*logDeviceTrackingState)(void *session, int32_t deviceType, uint64_t timestamp, void *previousPose, void *previousMeta, void *currentPose,
                               void *currentMeta) = nullptr;
void logDeviceTrackingStateHook(void *session, int32_t deviceType, uint64_t timestamp, void *previousPose, void *previousMeta, void *currentPose,
                                void *currentMeta) {
  char *trackingFlag = reinterpret_cast<char *>(currentMeta) + 0x8;

  int32_t controller = -1;

  if (deviceType == k_driverDeviceTypeSenseLeft) {
    controller = 0;
  } else if (deviceType == k_driverDeviceTypeSenseRight) {
    controller = 1;
  }

  if (controller != -1) {
    SenseController &senseController = SenseController::GetControllerByIsLeft(controller == 0 ? true : false);
    bool isTracking = (*trackingFlag == 9);

    senseController.SetIsTracking(isTracking, GetMicroseconds());
  }

  logDeviceTrackingState(session, deviceType, timestamp, previousPose, previousMeta, currentPose, currentMeta);
}

int32_t (*libpad_SendOutputReport)(int32_t device, const uint8_t *buffer, uint16_t size) = nullptr;
int32_t libpad_SendOutputReportHook(int32_t device, const uint8_t *buffer, uint16_t size) {
  if (size != sizeof(SenseControllerPCModePacket_t)) {
    return libpad_SendOutputReport(device, buffer, size);
  }

  try {
    SenseController &controller = SenseController::GetControllerByPadHandle(device);
    if (controller.GetHandle() == NULL) {
      return libpad_SendOutputReport(device, buffer, size);
    }
    controller.SetTrackingControllerSettings(reinterpret_cast<const SenseControllerPCModePacket_t *>(buffer));
  } catch (const std::runtime_error &) {
    // No controller with the given pad handle.
    return 0x8001002b;
  }

  return 0;
}

static int (*g_fn_libpadIsInitialized)() = nullptr;
static uint64_t (*g_fn_libpadResendDeviceSettings)(int32_t padHandle, uint64_t hostTimestamp) = nullptr;
static void (*g_fn_libpadAppendReceiveDataSense)(int32_t padHandle, ProcessedControllerState *pState, uint8_t isBt) = nullptr;
static int32_t (*g_fn_libpadCreateDeviceSense)(int32_t padHandle, uint16_t devType, uint16_t subId1, uint32_t devInterface, void *param_132, void *param_1b4,
                                               uint32_t isBt, const void *calibInfo, uint8_t flag) = nullptr;
static void (*g_fn_libpadFreeDevice)(int32_t padHandle) = nullptr;
static char (*g_fn_isSense)(uint16_t vid, uint16_t pid) = nullptr;
static int (*g_fn_libpadDisconnect)(void *pDev, int32_t reason) = nullptr;
static int (*g_fn_checkReportSize)(void *pDev, size_t reportSize, uint32_t caps) = nullptr;
static int (*g_fn_checkSupportedFeatureReport)(void *pDev, void *pMem, uint16_t caps) = nullptr;
static void (*g_fn_libpadFreeHidDevice)(void *pDev) = nullptr;
static void (*g_fn_freeThreadHandle)(uintptr_t threadHandle) = nullptr;
static int (*g_fn_getFirmwareInfo)(void *pDev, void *pBuf, size_t size, uint8_t isBt) = nullptr;
static void (*g_fn_parseSenseInputReport)(void *pDev, const void *pReport, uint32_t size, uint8_t isBt, ProcessedControllerState *pState) = nullptr;
static void (*g_fn_parseCalibration)(void *pOutCalib, const void *pFeatureBuf, int32_t chunkIndex) = nullptr;
static int (*g_fn_libpadDeviceLock)() = nullptr;
static int (*g_fn_libpadDeviceUnlock)() = nullptr;
static char (*g_fn_hasCrcErrorOnBtHid)(uint8_t reportType, const void *pData, uint32_t size) = nullptr;

static uint8_t *g_p_InputDeviceReportThreadLoop = nullptr;
static uint8_t *g_p_StopThread = nullptr;
static uintptr_t *g_p_deviceThreads = nullptr;

static void ResolveLibpadSymbols(uintptr_t baseAddress) {
  g_fn_libpadIsInitialized = decltype(g_fn_libpadIsInitialized)(baseAddress + 0x1BC440);
  g_fn_libpadResendDeviceSettings = decltype(g_fn_libpadResendDeviceSettings)(baseAddress + 0x1C1720);
  g_fn_libpadAppendReceiveDataSense = decltype(g_fn_libpadAppendReceiveDataSense)(baseAddress + 0x1C6EE0);
  g_fn_libpadCreateDeviceSense = decltype(g_fn_libpadCreateDeviceSense)(baseAddress + 0x1C7B10);
  g_fn_libpadFreeDevice = decltype(g_fn_libpadFreeDevice)(baseAddress + 0x1C7E90);
  g_fn_isSense = decltype(g_fn_isSense)(baseAddress + 0x1C9440);
  g_fn_libpadDisconnect = decltype(g_fn_libpadDisconnect)(baseAddress + 0x1CA7E0);
  g_fn_checkReportSize = decltype(g_fn_checkReportSize)(baseAddress + 0x1CC9F0);
  g_fn_checkSupportedFeatureReport = decltype(g_fn_checkSupportedFeatureReport)(baseAddress + 0x1CCA80);
  g_fn_libpadFreeHidDevice = decltype(g_fn_libpadFreeHidDevice)(baseAddress + 0x1CE6C0);
  g_fn_freeThreadHandle = decltype(g_fn_freeThreadHandle)(baseAddress + 0x1CE8A0);
  g_fn_getFirmwareInfo = decltype(g_fn_getFirmwareInfo)(baseAddress + 0x1CFCA0);
  g_fn_parseSenseInputReport = decltype(g_fn_parseSenseInputReport)(baseAddress + 0x1D1D10);
  g_fn_parseCalibration = decltype(g_fn_parseCalibration)(baseAddress + 0x1D2A90);
  g_fn_libpadDeviceLock = decltype(g_fn_libpadDeviceLock)(baseAddress + 0x1D42D0);
  g_fn_libpadDeviceUnlock = decltype(g_fn_libpadDeviceUnlock)(baseAddress + 0x1D4300);
  g_fn_hasCrcErrorOnBtHid = decltype(g_fn_hasCrcErrorOnBtHid)(baseAddress + 0x1D43F0);

  g_p_InputDeviceReportThreadLoop = decltype(g_p_InputDeviceReportThreadLoop)(baseAddress + 0x5B1577);
  g_p_StopThread = decltype(g_p_StopThread)(baseAddress + 0x5B157A);
  g_p_deviceThreads = decltype(g_p_deviceThreads)(baseAddress + 0x5CAD80);

  g_p_activeParamCtrlIdx = reinterpret_cast<uint8_t *>(baseAddress + 0x350D99);
  g_p_oneSubGridTimeUs = reinterpret_cast<float *>(baseAddress + 0x350CE4);
  g_p_prescanTimeUs = reinterpret_cast<int32_t *>(baseAddress + 0x350CE8);
  g_p_broadTimeUs = reinterpret_cast<int32_t *>(baseAddress + 0x350CEC);
  g_p_bgTimeUs = reinterpret_cast<int32_t *>(baseAddress + 0x350CF0);
  g_p_stableTimeUs = reinterpret_cast<int32_t *>(baseAddress + 0x350CF4);

  g_p_stablePeriod = reinterpret_cast<uint8_t *>(baseAddress + 0x363040);
  g_p_bgPeriod = reinterpret_cast<uint8_t *>(baseAddress + 0x363041);
  g_p_broadPeriod = reinterpret_cast<uint8_t *>(baseAddress + 0x363042);
  g_p_prescanPeriod = reinterpret_cast<uint8_t *>(baseAddress + 0x363043);

  g_p_broadToBgOffsetUs = reinterpret_cast<int32_t *>(baseAddress + 0x363044);
  g_p_stableToBgOffsetUs = reinterpret_cast<int32_t *>(baseAddress + 0x363048);
  g_p_bgToStableOffsetUs = reinterpret_cast<int32_t *>(baseAddress + 0x363090);
}

struct PadContext {
  uintptr_t unk0;
  int32_t padHandle;
  uint32_t unk0C;
  HANDLE hidHandle;
  uintptr_t threadId;
  uint16_t vid;
  uint16_t pid;
  uint32_t devInterface;
  uint8_t unk28[0x10A];
  uint8_t param_132[0x82];
  uint8_t param_1b4[1];
};

void libpad_deviceThreadHook(PadContext *padContext) {
  HANDLE hThread = GetCurrentThread();
  SetThreadPriority(hThread, 0xf);

  uintptr_t threadId = padContext->threadId;
  HANDLE hidHandle = padContext->hidHandle;
  int32_t padHandle = padContext->padHandle;
  uint16_t vid = padContext->vid;
  uint16_t pid = padContext->pid;
  uint32_t devInterface = padContext->devInterface;

  bool isLeft = vid == 0x054C && pid == 0x0E45;

  Util::DriverLog("[Device Thread] Entry for handle={}, padHandle={}, vid={:#x}, pid={:#x}, devInterface={:#x}", hidHandle, padHandle, vid, pid, devInterface);

  PHIDP_PREPARSED_DATA preparsedData = nullptr;
  if (!HidD_GetPreparsedData(hidHandle, &preparsedData)) {
    Util::DriverLog("[Device Thread] HidD_GetPreparsedData failed! LastError={:#x}", GetLastError());
    HidD_FreePreparsedData(preparsedData);

    g_fn_libpadFreeHidDevice(padContext);
    g_fn_freeThreadHandle(threadId);

    _endthread();
    return;
  }

  HIDP_CAPS caps = {};
  if (HidP_GetCaps(preparsedData, &caps) != HIDP_STATUS_SUCCESS) {
    Util::DriverLog("[Device Thread] HidP_GetCaps failed!");
    HidD_FreePreparsedData(preparsedData);

    g_fn_libpadFreeHidDevice(padContext);
    g_fn_freeThreadHandle(threadId);

    _endthread();
    return;
  }

  USHORT numValueCaps = caps.NumberInputValueCaps;
  std::vector<HIDP_VALUE_CAPS> valueCaps(numValueCaps);

  if (HidP_GetValueCaps(HidP_Input, valueCaps.data(), &numValueCaps, preparsedData) != HIDP_STATUS_SUCCESS) {
    Util::DriverLog("[Device Thread] HidP_GetValueCaps failed!");
    HidD_FreePreparsedData(preparsedData);

    g_fn_libpadFreeHidDevice(padContext);
    g_fn_freeThreadHandle(threadId);

    _endthread();
    return;
  }

  size_t inputReportByteLength = caps.InputReportByteLength;
  size_t featureReportByteLength = caps.FeatureReportByteLength;

  int checkSizeRet = g_fn_checkReportSize(padContext, inputReportByteLength, static_cast<uint32_t>(featureReportByteLength));
  if (checkSizeRet != 0) {
    Util::DriverLog("[Device Thread] checkReportSize failed with code={}", checkSizeRet);
    HidD_FreePreparsedData(preparsedData);

    g_fn_libpadFreeHidDevice(padContext);
    g_fn_freeThreadHandle(threadId);

    _endthread();
    return;
  }

  std::vector<uint8_t> featureReportBuf(featureReportByteLength, 0);
  int supportedFeature = g_fn_checkSupportedFeatureReport(padContext, valueCaps.data(), numValueCaps);

  uint8_t isBt = (inputReportByteLength == 0x4e) ? 1 : 0;
  size_t readBufSize = isBt ? 32 * 78 : 32 * 64;

  std::vector<char> inputReadBuf(readBufSize, 0);

  int fwRet = g_fn_getFirmwareInfo(padContext, featureReportBuf.data(), featureReportByteLength, isBt);
  Util::DriverLog("[Device Thread] getFirmwareInfo returned {}", fwRet);

  bool isSenseDev = g_fn_isSense(vid, pid) != 0;
  Util::DriverLog("[Device Thread] isSenseDev={}, isBt={}, readBufSize={}", isSenseDev, isBt, readBufSize);

  if (isSenseDev) {
    uint8_t motionCalibData[0x80] = {0};
    memset(featureReportBuf.data(), 0, featureReportByteLength);
    int calibChunk = 0;

    do {
      featureReportBuf[0] = 5;
      if (!HidD_GetFeature(hidHandle, featureReportBuf.data(), 0x40)) {
        Util::DriverLog("[Device Thread] HidD_GetFeature(5) failed at chunk {}, LastError={:#x}", calibChunk, GetLastError());
        break;
      }

      int32_t chunkIndex = static_cast<int32_t>(featureReportBuf[1]) & 0x7f;
      g_fn_parseCalibration(motionCalibData, featureReportBuf.data(), chunkIndex);

      calibChunk++;
    } while (static_cast<int8_t>(featureReportBuf[1]) >= 0);

    Util::DriverLog("[Device Thread] Calling libpadCreateDeviceSense...");
    int createRet = g_fn_libpadCreateDeviceSense(padHandle, vid, pid, devInterface, padContext->param_132, padContext->param_1b4, isBt, motionCalibData, 1);
    Util::DriverLog("[Device Thread] libpadCreateDeviceSense returned {:#x}", createRet);
    if (createRet >= 0) {
      SenseController &senseController = SenseController::GetControllerByIsLeft(isLeft);
      senseController.SetHandle(isBt ? hidHandle : NULL, padHandle);

      int isInit = g_fn_libpadIsInitialized();
      uint8_t loopFlag = *g_p_InputDeviceReportThreadLoop;
      Util::DriverLog("[Device Thread] Entering polling loop: isInit={}, loopFlag={}", isInit, loopFlag);

      OVERLAPPED readOverlapped = {};
      readOverlapped.hEvent = CreateEvent(NULL, TRUE, FALSE, NULL);

      while (g_fn_libpadIsInitialized() != 0 && *g_p_InputDeviceReportThreadLoop != '\0') {
        ResetEvent(readOverlapped.hEvent);
        DWORD bytesRead = 0;
        BOOL readOk = ReadFile(hidHandle, inputReadBuf.data(), static_cast<DWORD>(readBufSize), &bytesRead, &readOverlapped);
        if (!readOk) {
          DWORD err = GetLastError();
          if (err == ERROR_IO_PENDING) {
            DWORD waitRes = WaitForSingleObject(readOverlapped.hEvent, 1000);
            if (waitRes == WAIT_OBJECT_0) {
              if (GetOverlappedResult(hidHandle, &readOverlapped, &bytesRead, FALSE)) {
                readOk = TRUE;
              }
            } else {
              CancelIo(hidHandle);
              continue;
            }
          } else {
            Util::DriverLog("[Device Thread] ReadFile failed! LastError={:#x}", err);
            break;
          }
        }

        if (bytesRead > 0x3f) {
          uint32_t reportCount = 0;
          if (isBt == 0) {
            if ((bytesRead & 0x3f) == 0) {
              reportCount = bytesRead >> 6;
            }
          } else {
            if ((bytesRead % 0x4e) == 0) {
              reportCount = bytesRead / 0x4e;
            }
          }

          uint64_t nowMicroseconds = GetMicroseconds();
          if (reportCount != 0) {
            for (uint32_t pktIdx = 1; pktIdx <= reportCount; pktIdx++) {
              size_t reportStride = isBt ? 0x4e : 0x40;
              char *pSingleReport = inputReadBuf.data() + ((pktIdx - 1) * reportStride);

              if (isBt != 0) {
                if (g_fn_hasCrcErrorOnBtHid(0xa1, pSingleReport, static_cast<uint32_t>(reportStride)) != '\0') {
                  continue;
                }
              }

              ProcessedControllerState controllerState = {};

              g_fn_parseSenseInputReport(padContext, pSingleReport, static_cast<uint32_t>(reportStride), isBt, &controllerState);

              SenseController &senseController = SenseController::GetControllerByIsLeft(isLeft);
              uint32_t devTimeMicros = controllerState.deviceTimestamp / k_unSenseUnitsPerMicrosecond;
              int32_t clockOffset = GetWraparoundDifference(devTimeMicros, static_cast<uint32_t>(nowMicroseconds));
              senseController.AddTimestampOffsetSample(static_cast<double>(clockOffset), nowMicroseconds);

              uint32_t hostTime =
                  (static_cast<uint32_t>(devTimeMicros) - static_cast<uint32_t>(senseController.GetTimestampOffset()) + k_unDeviceTimestampModulus) %
                  k_unDeviceTimestampModulus;
              int32_t difference = GetWraparoundDifference(hostTime, static_cast<uint32_t>(nowMicroseconds));
              controllerState.hostReceiveTime = nowMicroseconds + difference;

              g_fn_libpadAppendReceiveDataSense(padHandle, &controllerState, isBt);
            }
          }

          if (*g_p_StopThread == '\0') {
            g_fn_libpadResendDeviceSettings(padHandle, nowMicroseconds);
          }
        }
      }

      if (readOverlapped.hEvent) {
        CloseHandle(readOverlapped.hEvent);
      }
    }
  }

  SenseController &senseController = SenseController::GetControllerByIsLeft(isLeft);
  senseController.SetHandle(NULL, -1);

  HidD_FreePreparsedData(preparsedData);
  if (isBt) {
    g_fn_libpadDisconnect(padContext, 0);
  }
  g_fn_libpadFreeDevice(padHandle);
  g_fn_libpadFreeHidDevice(padContext);
  g_fn_freeThreadHandle(threadId);

  _endthread();
}

static void (*g_fn_libpadProcessImu)(uintptr_t padDevice, uintptr_t dstState, uintptr_t srcRaw) = nullptr;
static void libpad_ProcessImuHook(uintptr_t padDevice, uintptr_t dstState, uintptr_t srcRaw) {
  if (padDevice != 0) {
    // Disable libpad's pre-rotation on accel (bit 0) and gyro (bit 1).
    // We do the rotation in UkfManager__setImuPoseHook (see the comments there).
    *reinterpret_cast<uint32_t *>(padDevice + 0xA8) &= ~3u;
  }
  g_fn_libpadProcessImu(padDevice, dstState, srcRaw);
}

void LibpadHooks::InstallHooks() {
  static HmdDriverLoader *pHmdDriverLoader = HmdDriverLoader::Instance();
  uintptr_t baseAddress = pHmdDriverLoader->GetBaseAddress();

  // libpad function for void libpad_ProcessImu(uintptr_t padDevice, uintptr_t dstState, uintptr_t srcRaw) @ 0x1D4A90
  HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x1D4A90), reinterpret_cast<void *>(libpad_ProcessImuHook),
                       reinterpret_cast<void **>(&g_fn_libpadProcessImu));

  if (DriverSettings::GetBool(STEAMVR_SETTINGS_USE_TOOLKIT_SYNC, SETTING_USE_TOOLKIT_SYNC_DEFAULT_VALUE)) {
    Util::DriverLog("Using custom controller/LED sync...");

    ResolveLibpadSymbols(baseAddress);

    // driver function for void CtrlTypeParamsLoad(void* trackerCtx, uint8_t ctrlType) @ 0x19B9E0
    HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x19B9E0), reinterpret_cast<void *>(ctrlTypeParamsLoadHook),
                         reinterpret_cast<void **>(&g_fn_ctrlTypeParamsLoad));

    // libpad function for void libpad_deviceMain(void* padContext) @ 0x1CE8E0
    HookLib::InstallHook(reinterpret_cast<void *>(baseAddress + 0x1CE8E0), reinterpret_cast<void *>(libpad_deviceThreadHook));

    // libpad function for uint32_t libpad_hostToDevice(LibpadTimeSync* timeSync, uint32_t host, uint32_t* outDevice) @ 0x1C09E0
    HookLib::InstallHook(reinterpret_cast<void *>(pHmdDriverLoader->GetBaseAddress() + 0x1C09E0), reinterpret_cast<void *>(libpad_hostToDeviceHook));

    // libpad function for uint32_t libpad_deviceToHost(LibpadTimeSync* timeSync, uint32_t device, ProcessedControllerState* outHost) @ 0x1C1520
    HookLib::InstallHook(reinterpret_cast<void *>(pHmdDriverLoader->GetBaseAddress() + 0x1C1520), reinterpret_cast<void *>(libpad_deviceToHostHook));

    // libpad function for void libpad_SetSyncLedCommand(LibpadTimeSync* timeSync, LibpadLedSync* ledSync, LedCommand* ledCommand, uint8_t commandSize, bool
    // isLeft) @ 0x1C1880
    HookLib::InstallHook(reinterpret_cast<void *>(pHmdDriverLoader->GetBaseAddress() + 0x1C1880), reinterpret_cast<void *>(libpad_SetSyncLedCommandHook),
                         reinterpret_cast<void **>(&libpad_SetSyncLedCommand));

    // libpad function for void libpad_SetSyncLedBaseTime(LibpadTimeSync* timeSync, LibpadLedSync* ledSync) @ 0x1C27D0
    HookLib::InstallHook(reinterpret_cast<void *>(pHmdDriverLoader->GetBaseAddress() + 0x1C27D0), reinterpret_cast<void *>(libpad_SetSyncLedBaseTimeHook),
                         reinterpret_cast<void **>(&libpad_SetSyncLedBaseTime));

    // TODO: this should be moved out
    // driver function for void logDeviceTrackingState(void* session, int32_t deviceType, uint64_t timestamp, void* previousPose, void* previousMeta, void*
    // currentPose, void* currentMeta) @ 0x161520
    HookLib::InstallHook(reinterpret_cast<void *>(pHmdDriverLoader->GetBaseAddress() + 0x161520), reinterpret_cast<void *>(logDeviceTrackingStateHook),
                         reinterpret_cast<void **>(&logDeviceTrackingState));
  }

  if (DriverSettings::GetBool(STEAMVR_SETTINGS_USE_ENHANCED_HAPTICS, SETTING_USE_TOOLKIT_SYNC_DEFAULT_VALUE)) {
    // libpad function for int32_t libpad_SendOutputReport(int32_t handle, uchar * buffer, uint16_t size) @ 0x1CBA20
    HookLib::InstallHook(reinterpret_cast<void *>(pHmdDriverLoader->GetBaseAddress() + 0x1CBA20), reinterpret_cast<void *>(libpad_SendOutputReportHook),
                         reinterpret_cast<void **>(&libpad_SendOutputReport));
  }
}

} // namespace psvr2_toolkit