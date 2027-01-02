#pragma once

#include "common.h"
#include "../common/util.h"
#include "driver_hooks/libpad_hooks.h"
#include "misc/write_file_async.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <atomic>
#include <mutex>

constexpr uint32_t k_unSenseSubsamples = 10000;
constexpr uint32_t k_unSenseMaxSamplePosition = k_senseSampleRate * k_unSenseSubsamples;
constexpr uint32_t k_unSenseHalfSamplePosition = k_unSenseMaxSamplePosition / 2;
constexpr uint8_t k_unSenseMaxHapticAmplitude = 127;

// Do not apply alignment
#pragma pack(push, 1)
struct SenseAdaptiveTriggerCommand_t {
  uint8_t mode;
  uint8_t commandData[10];
};

struct SenseResponse_t {
  uint8_t unkData1[29];
  uint32_t timeStampMicrosecondsLastSend;
  uint8_t unkData2[12];
  uint32_t inputReportMicroseconds;
  uint32_t timeStampMicrosecondsCurrent;
  uint8_t unkData3[25];
};
static_assert(sizeof(SenseResponse_t) == 78, "Size of SenseResponse_t is not 78 bytes!");

struct SenseLED_t {
  uint8_t phase;
  uint8_t sequenceNumber; // Increment when this struct changes
  uint8_t periodId;
  uint32_t cyclePosition; // For PRESCAN, this sets the position in the cycle, for other phases this is an offset from the existing cycle position.
  uint32_t cycleLength;   // Length of the cycle
  uint8_t ledBlink[4];    // Unsure of what this is used for, but it looks like it is used for blinking the LEDs in a certain pattern.
};
static_assert(sizeof(SenseLED_t) == 15, "Size of SenseLED_t is not 15 bytes!");

struct SenseControllerSettings_t {
  uint8_t unkSettingsBit0 : 1;
  uint8_t rumbleEmulation : 1;
  uint8_t adaptiveTriggerSetEnable : 1;
  uint8_t intensityIncreaseSetEnable : 1; // Required to allow going from off to some level of intensity.
  uint8_t intensityReductionSetEnable : 1;
  uint8_t unkSettingsBit5 : 1;
  uint8_t unkSettingsBit6 : 1;
  uint8_t unkSettingsBit7 : 1;

  uint8_t unkSettingsBit8 : 1;
  uint8_t unkSettingsBit9 : 1;
  uint8_t statusLEDSetEnable : 1;
  uint8_t unkSettingsBit11 : 1;
  uint8_t unkSettingsBit12 : 1;
  uint8_t unkSettingsBit13 : 1;
  uint8_t unkSettingsBit14 : 1;
  uint8_t unkSettingsBit15 : 1;

  uint8_t rumbleIntensity;
  uint8_t unkData1; // Sony driver sometimes sets this to 0x82 for a report. Not sure what it does.
  SenseAdaptiveTriggerCommand_t adaptiveTriggerData;
  uint32_t timeStampMicrosecondsLastSend;
  SenseLED_t ledData;

  // From 0x0 (no reduction) to 0x7 (max reduction). Decreases in 12.5% increments.
  uint8_t hapticsIntensityReduction : 4;
  uint8_t triggerIntensityReduction : 4;

  bool ledEnable;
  uint8_t unkData3;
  uint8_t unkData4;
};
static_assert(sizeof(SenseControllerSettings_t) == 38, "Size of SenseControllerSettings_t is not 38 bytes!");

// This assumes mode 0xa0.
struct SenseControllerPacket_t {
  uint8_t reportId;
  uint8_t mode;     // This does seem to change the layout of the struct depending on how this is set.
  uint8_t unkData1; // Enables or disables some stuff, but doesn't seem to change the layout?
  SenseControllerSettings_t settings;
  uint8_t packetNum;                   // Incremented every time we send a packet to this controller.
  uint8_t hapticPCM[k_senseChunkSize]; // 3000hz, 8 bit signed PCM data. This means we must send PCM packets at a rate of 93.75 times per second.
  uint8_t crc[4];                      // uint8_t for alignment
};
static_assert(sizeof(SenseControllerPacket_t) == 78, "Size of SenseControllerPacket_t is not 78 bytes!");

// This assumes mode 0xa2.
struct SenseControllerPCModePacket_t {
  uint8_t mode; // This does seem to change the layout of the struct depending on how this is set.
  SenseControllerSettings_t settings;
  uint8_t padding[9];
};
static_assert(sizeof(SenseControllerPCModePacket_t) == 0x30, "Size of SenseControllerPacket_t is not 78 bytes!");
#pragma pack(pop)

typedef std::array<int8_t, k_senseChunkSize> PCMBufferType;

namespace psvr2_toolkit {
class SenseController {
public:
  SenseController(bool isLeft) : isLeft(isLeft) {}
  ~SenseController() = default;

  static void Initialize();
  static void Destroy();

  void SetGeneratedHaptic(float freq, uint32_t amp, uint32_t sampleCount);
  void MixPCM(const PCMBufferType &newPCMData);
  void ResetPCM();

  const SenseControllerPCModePacket_t &GetTrackingControllerSettings() { return driverTrackingData; };

  void SetTrackingControllerSettings(const SenseControllerPCModePacket_t *data);
  void SetAdaptiveTriggerData(const SenseAdaptiveTriggerCommand_t *data);

  void SetIsTracking(bool tracking, uint64_t timestamp) {
    std::scoped_lock<std::mutex> lock(this->controllerMutex);
    this->isTracking = tracking;
    if (tracking) {
      this->lastTrackedTimestamp = timestamp;
    }
  }

  bool GetTrackingState(uint64_t &outLastTrackedTimestamp) {
    std::scoped_lock<std::mutex> lock(this->controllerMutex);
    outLastTrackedTimestamp = this->lastTrackedTimestamp;
    return this->isTracking;
  }

  void SetCalibrating(bool calibrating) {
    std::scoped_lock<std::mutex> lock(this->controllerMutex);
    this->calibrating = calibrating;
  }

  void SetLibpadSyncs(LibpadTimeSync *timeSync, LibpadLedSync *ledSync) {
    std::scoped_lock<std::mutex> lock(this->controllerMutex);
    this->timeSync = timeSync;
    this->ledSync = ledSync;
  }

  void GetLibpadSyncs(LibpadTimeSync *&outTimeSync, LibpadLedSync *&outLedSync) {
    std::scoped_lock<std::mutex> lock(this->controllerMutex);
    outTimeSync = this->timeSync;
    outLedSync = this->ledSync;
  }

  bool IsConnected() {
    std::scoped_lock<std::mutex> lock(this->controllerMutex);
    return this->padHandle != -1;
  }

  int32_t GetLatencyOffset() {
    std::scoped_lock<std::mutex> lock(this->controllerMutex);
    return this->offsetLatency;
  }

  void SetLatencyOffset(int32_t newOffsetLatency) {
    std::scoped_lock<std::mutex> lock(this->controllerMutex);
    this->offsetLatency = newOffsetLatency;
  }

  double GetTimestampOffset() {
    std::scoped_lock<std::mutex> lock(this->controllerMutex);
    return this->timeStampOffset + this->offsetLatency;
  }

  bool GetHasTimestampOffset() {
    std::scoped_lock<std::mutex> lock(this->controllerMutex);
    return this->hasTimestampOffset;
  }

  void AddTimestampOffsetSample(double sample, uint64_t now) {
    std::scoped_lock<std::mutex> lock(this->controllerMutex);

    // Average in the new sample with exponential decay.
    // We'll use this as a sanity check to make sure we're not off by a lot.
    this->averageSample = this->averageSample * 0.999 + sample * 0.001;

    // Reset if the average sample is more than 10000 microseconds off or we don't have a timestamp offset
    if (!this->hasTimestampOffset || std::abs(this->timeStampOffset - this->averageSample) > 10000.0) {
      this->timeStampOffset = sample;
      this->averageSample = sample;
      this->driftRate = 0.0;
      this->startTimestamp = now;
      this->regWeight = 1.0;
      this->regMeanT = 0.0;
      this->regMeanY = sample;
      this->regVarT = 0.0;
      this->regCovTY = 0.0;
      this->hasTimestampOffset = true;

      Util::DriverLog("[{}] Reset timestamp offset", this->isLeft ? "L" : "R");
    } else {
      double dt = std::min(static_cast<double>(now - this->lastSampleTimestamp) / 1.0E6, 0.1);

      if (dt > 0.0) {
        double tRel = static_cast<double>(now - this->startTimestamp) / 1.0E6;
        double decay = std::exp(-dt / 600.0);
        this->regWeight = this->regWeight * decay + 1.0;
        double alpha = 1.0 / this->regWeight;

        double dtMean = tRel - this->regMeanT;
        double dyMean = sample - this->regMeanY;
        this->regMeanT += alpha * dtMean;
        this->regMeanY += alpha * dyMean;
        this->regVarT = this->regVarT * decay + (1.0 - alpha) * dtMean * dtMean;
        this->regCovTY = this->regCovTY * decay + (1.0 - alpha) * dtMean * dyMean;

        // Wait until we have enough spread before applying slope
        if (this->regVarT > 100.0) {
          // From -200ppm to 200ppm. Hopefully there is nothing outside of those bounds...
          this->driftRate = std::clamp(this->regCovTY / this->regVarT, -200.0, 200.0);
        }

        // Pull the offset to follow the current drift rate to make sure
        // it doesn't "float" for some machines with high clock skew (like 40ppm or more)
        this->timeStampOffset += this->driftRate * dt;
        double pull = this->calibrating ? 0.15 : 0.003;
        this->timeStampOffset = std::lerp(this->timeStampOffset, this->averageSample, pull * dt);
      }

      if (this->timeStampOffset < sample) {
        double a = (this->calibrating || this->offsetLatency == -1) ? 1.0 : 0.01;
        this->timeStampOffset = std::lerp(this->timeStampOffset, sample, a);
      }
    }

    this->lastSampleTimestamp = now;
  }

  void ClearTimestampOffset() {
    std::scoped_lock<std::mutex> lock(this->controllerMutex);
    this->hasTimestampOffset = false;

    // Also reset offset for latency
    this->offsetLatency = -1;
  }

  const void *GetHandle();
  void SetHandle(void *handle, int padHandle);

  void SendToDevice();

  static SenseController &GetLeftController() { return leftController; }
  static SenseController &GetRightController() { return rightController; }

  static SenseController &GetControllerByPadHandle(int padHandle) {
    std::scoped_lock<std::mutex, std::mutex> lock1(leftController.controllerMutex, rightController.controllerMutex);

    if (leftController.padHandle == padHandle) {
      return leftController;
    } else if (rightController.padHandle == padHandle) {
      return rightController;
    }
    throw std::runtime_error("No controller with the given pad handle.");
  }

  static SenseController &GetControllerByIsLeft(bool isLeft) { return isLeft ? leftController : rightController; }

  const bool isLeft;

  // Should visible LEDs on the controllers be on or off?
  // This should be set to false to save power when the user is wearing the headset and doesn't need to see the LEDs.
  static std::atomic<bool> g_StatusLED;

  static std::atomic<uint8_t> g_ShouldResetLEDTrackingInTicks;

private:
  void *handle = NULL;
  int padHandle = -1;
  std::mutex controllerMutex;

  double timeStampOffset = 0.0;
  double averageSample = 0.0;
  double driftRate = 0.0;
  bool hasTimestampOffset = false;
  uint64_t lastSampleTimestamp = 0;
  uint64_t startTimestamp = 0;

  double regWeight = 0.0;
  double regMeanT = 0.0;
  double regMeanY = 0.0;
  double regVarT = 0.0;
  double regCovTY = 0.0;

  bool isTracking = false;
  uint64_t lastTrackedTimestamp = 0;

  bool calibrating = false;

  int32_t offsetLatency = -1;

  LibpadTimeSync *timeSync = nullptr;
  LibpadLedSync *ledSync = nullptr;

  AsyncFileWriter asyncWriter;

  SenseControllerPCModePacket_t driverTrackingData = {};
  SenseAdaptiveTriggerCommand_t adaptiveTriggerData = {};

  static SenseController leftController;
  static SenseController rightController;

  uint8_t hapticPacketIncrement = 0;

  uint32_t hapticPosition = 0;
  uint32_t hapticSamplesLeft = 0;
  uint32_t hapticAmp = 0;
  float hapticFreq = 0.0f;

  PCMBufferType pcmData;
};
} // namespace psvr2_toolkit
