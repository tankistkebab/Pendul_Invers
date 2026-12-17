#include "tasks.h"
#include "shared.h"
#include "safety.h"

// Task de afisare a datelor de diagnostic (nucleul 0, prio 1, ~10 Hz).
void TelemetryTask(void *parameter) {
    (void)parameter;

    TimingData data;
    uint32_t printedLines = 0;

    Serial.printf("TelemetryTask ruleaza pe core: %d\n", xPortGetCoreID());

    for (;;) {
        if (xQueueReceive(telemetryQueue, &data, portMAX_DELAY) == pdTRUE) {
            // Mesajele aferente comenzii 'z' sunt tiparite aici, nu din MotorTask.
            int zr = zeroResult.exchange(0);
            if (zr > 0) {
                Serial.println("Origine resetata. Rearmare cu 'a'.");
            } else if (zr < 0) {
                Serial.println("Resetare origine refuzata.");
            }

            const float radToDeg = 180.0f / (float)PI;

            Serial.printf(
                "Cyc: %lu/%lu | P: %lld [%lld..%lld] us | ExecMax: %lu us | Missed: %lu | "
                "Th: %.2f deg (off %d) | OmF: %.3f | ThRef: %.2f (I: %.2f, Avg: %.2f) | "
                "Acc: %.3f | VRef: %.3f | "
                "X: %.2f mm | V: %.3f | VRx: %.3f | "
                "UART: %lu [%lu..%lu] us | MExecMax: %lu us | MMissed: %lu | "
                "StopLat: %ld us | "
                "AS5600:%s Enc:%s Vel:%s Rdy:%s Cmd:%s Ctl:%s | "
                "State:%s Step:%d StopACK:%s DisACK:%s\n",
                (unsigned long)data.angleCycles,
                (unsigned long)data.positionCycles,
                (long long)data.period_us,
                (long long)data.periodMin_us,
                (long long)data.periodMax_us,
                (unsigned long)data.execMax_us,
                (unsigned long)data.missedCycles,
                data.theta * radToDeg,
                data.angleOffset,
                data.omegaFiltered,
                data.thetaRef * radToDeg,
                data.thetaI * radToDeg,
                data.thetaAvg * radToDeg,
                data.acceleration,
                data.vRef,
                data.motor.position * 1000.0f,
                data.motor.velocity,
                data.motor.receivedVRef,
                (unsigned long)data.motor.readTime_us,
                (unsigned long)data.motor.uartMin_us,
                (unsigned long)data.motor.uartMax_us,
                (unsigned long)data.motor.execMax_us,
                (unsigned long)data.motor.missedCycles,
                (long)data.stopLatency_us,
                data.angleValid ? "OK" : "ERR",
                data.motor.positionValid ? "OK" : "ERR",
                data.motor.velocityValid ? "OK" : "ERR",
                data.motorReady ? "Y" : "N",
                data.motor.commandFresh ? "OK" : "ERR",
                data.controlAllowed ? "ON" : "OFF",
                getTestStateName(data.state),
                data.appliedStep,
                data.stopAcknowledged ? "Y" : "N",
                data.disableAcknowledged ? "Y" : "N");

            printedLines++;
            if (printedLines % stackPrintTelemetryDivider == 0) {
                stackFreeTelemetry.store((uint32_t)uxTaskGetStackHighWaterMark(nullptr));
                Serial.printf(
                    "StackFree [B] - Ctrl:%lu Mot:%lu Cmd:%lu Tel:%lu\n",
                    (unsigned long)stackFreeControl.load(),
                    (unsigned long)stackFreeMotor.load(),
                    (unsigned long)stackFreeCommand.load(),
                    (unsigned long)stackFreeTelemetry.load());
            }
        }
    }
}
