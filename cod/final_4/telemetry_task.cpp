#include "tasks.h"
#include "shared.h"
#include "safety.h"

// ============================================================
// 9. TELEMETRY TASK - NUCLEUL 0
// ============================================================

// Task responsabil pentru receptionarea si afisarea datelor
// de diagnostic in Serial Monitor.
//
// Separarea afisarii de task-ul de control reduce influenta
// comunicatiei Serial asupra executiei periodice a regulatoarelor.
void TelemetryTask(void *parameter) {

    // Structura locala in care sunt receptionate datele.
    TimingData data;

    // Afisarea nucleului pe care ruleaza task-ul.
    Serial.print("TelemetryTask ruleaza pe core: ");
    Serial.println(xPortGetCoreID());

    for (;;) {

        // Task-ul ramane blocat pana cand sunt disponibile
        // date in coada de telemetrie.
        //
        // portMAX_DELAY permite asteptarea fara a consuma
        // inutil timp de procesor prin interogare continua.
        if (xQueueReceive(
                telemetryQueue,
                &data,
                portMAX_DELAY
            ) == pdTRUE) {

            // Afisarea informatiilor de temporizare, a datelor
            // senzorului si a rezultatelor regulatorului.
            //
            // Unghiurile sunt convertite in grade exclusiv
            // pentru afisare. Calculele se efectueaza in radiani.
            Serial.printf(
    "Angle cycles: %lu | Position cycles: %lu | "
    "Period: %lld us | Missed: %lu | "
    "Theta: %.2f deg | Offset: %d | OmegaF: %.4f rad/s | "
    "ThetaRef: %.2f deg | ThetaI: %.2f deg | ThetaAvg: %.2f deg | "
    "Acc: %.4f m/s^2 | "
    "VRef: %.4f m/s | "
    "X: %.2f mm | V: %.4f m/s | "
    "VReceived: %.4f m/s | "
    "UART: %lu us | MotorMissed: %lu | "
    "AS5600: %s | Encoder: %s | "
    "Velocity: %s | Ready: %s | "
    "Command: %s | Control: %s | "
"State: %s | Step: %d | StopACK: %s | DisableACK: %s\n",

    (unsigned long)data.angleCycles,
    (unsigned long)data.positionCycles,
    (long long)data.period_us,
    (unsigned long)data.missedCycles,
    data.theta * 180.0f / PI,
    data.angleOffset,
    data.omegaFiltered,
    data.thetaRef * 180.0f / PI,
    data.thetaI * 180.0f / PI,
    data.thetaAvg * 180.0f / PI,
    data.acceleration,
    data.vRef,
    data.motor.position * 1000.0f,
    data.motor.velocity,
    data.motor.receivedVRef,
    (unsigned long)data.motor.readTime_us,
    (unsigned long)data.motor.missedCycles,
    data.angleValid ? "OK" : "ERROR",
    data.motor.positionValid ? "OK" : "ERROR",
    data.motor.velocityValid ? "OK" : "ERROR",
    data.motorReady ? "YES" : "NO",
    data.motor.commandFresh ? "OK" : "ERROR",
    data.controlAllowed ? "ON" : "OFF",
getTestStateName(testState.load()),
appliedStep.load(),
stopAcknowledged.load() ? "YES" : "NO",
disableAcknowledged.load() ? "YES" : "NO"
);
        }
    }
}
