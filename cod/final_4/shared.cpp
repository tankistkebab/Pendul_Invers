// shared.cpp - definitiile obiectelor FreeRTOS si ale datelor comune.
#include "shared.h"

QueueHandle_t telemetryQueue = nullptr;
SemaphoreHandle_t positionMutex = nullptr;
QueueHandle_t motorQueue = nullptr;
SemaphoreHandle_t motorReadySemaphore = nullptr;
SemaphoreHandle_t commandSemaphore = nullptr;

// Date comune accesate de MotorTask si ControlTask (initial invalide).
MotorData motorData = {
    NAN, false, 0, 0, NAN, false, 0.0f, false, 0, 0, 0, 0
};

std::atomic<bool> zeroRequest{false};
std::atomic<int> zeroResult{0};
std::atomic<int> activeAngleOffset{angleOffset};
std::atomic<int> latestRawAngle{-1};
std::atomic<uint32_t> armSeq{0};

std::atomic<int> testState{WAIT_ARM};
std::atomic<bool> driverReady{false};
std::atomic<bool> stopAcknowledged{false};
std::atomic<bool> disableAcknowledged{false};
std::atomic<int> appliedStep{0};

std::atomic<uint32_t> stopRequestedAt_us{0};
std::atomic<bool> stopLatencyPending{false};
std::atomic<int32_t> lastStopLatency_us{-1};

std::atomic<uint32_t> stackFreeControl{0};
std::atomic<uint32_t> stackFreeMotor{0};
std::atomic<uint32_t> stackFreeCommand{0};
std::atomic<uint32_t> stackFreeTelemetry{0};
