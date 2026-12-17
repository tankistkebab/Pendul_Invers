#include "tasks.h"
#include "shared.h"
#include "as5600.h"
#include "safety.h"

// Task-ul principal de control (nucleul 1, prio 4, perioada 5 ms / 200 Hz).
// Nu blocheaza niciodata in asteptarea altui task (toate operatiile IPC au timeout 0).
void ControlTask(void *parameter) {
    (void)parameter;

    Serial.printf("ControlTask ruleaza pe core: %d\n", xPortGetCoreID());
    stackFreeControl.store((uint32_t)uxTaskGetStackHighWaterMark(nullptr));

    const TickType_t period = pdMS_TO_TICKS(Ts_angle_ms);
    TickType_t lastWakeTime = xTaskGetTickCount();
    int64_t previousTime = esp_timer_get_time();

    uint32_t angleCycles = 0;
    uint32_t positionCycles = 0;
    uint32_t missedCycles = 0;
    int64_t periodMin_us = LLONG_MAX;
    int64_t periodMax_us = 0;
    uint32_t execMax_us = 0;

    float previousTheta = 0.0f;
    float omega = 0.0f;
    float omegaFiltered = 0.0f;
    bool previousAngleValid = false;

    float thetaRef = 0.0f;
    float positionIntegral = 0.0f;
    float thetaI = 0.0f;

    float thetaSum = 0.0f;
    uint32_t thetaCount = 0;
    float thetaAvg = 0.0f;

    int currentOffset = activeAngleOffset.load();
    int previousOffset = currentOffset;
    uint32_t currentArmSeq = 0;

    float acceleration = 0.0f;
    float vRef = 0.0f;

    MotorData motorSnapshot = {
        NAN, false, 0, 0, NAN, false, 0.0f, false, 0, 0, 0, 0
    };
    bool motorReady = false;

    for (;;) {
        // A. Masurarea perioadei reale de executie.
        const int64_t currentTime = esp_timer_get_time();
        const int64_t dt = currentTime - previousTime;
        previousTime = currentTime;

        if (angleCycles > 0) {
            if (dt < periodMin_us) {
                periodMin_us = dt;
            }
            if (dt > periodMax_us) {
                periodMax_us = dt;
            }
        }

        // B. Citirea senzorului AS5600 (I2C, timeout 2 ms).
        int rawAngle = readRegister(RAW_ANGLE_REG, 2);
        int status = -1;
        if (rawAngle >= 0) {
            rawAngle &= 0x0FFF;
            status = readRegister(STATUS_REG, 1);
        }

        // C. Validarea si calibrarea unghiului.
        bool angleValid = false;
        float theta = NAN;

        if (rawAngle >= 0 && status >= 0) {
            const bool magnetDetected  = (status & 0x20) != 0;
            const bool magnetTooWeak   = (status & 0x10) != 0;
            const bool magnetTooStrong = (status & 0x08) != 0;
            angleValid = magnetDetected && !magnetTooWeak && !magnetTooStrong;

            if (angleValid) {
                currentOffset = activeAngleOffset.load();
                if (currentOffset != previousOffset) {
                    // Evita varful de derivata la schimbarea offsetului cu 'c' / 'r'.
                    previousAngleValid = false;
                    omega = 0.0f;
                    omegaFiltered = 0.0f;
                    previousOffset = currentOffset;
                }

                int angleCounts = rawAngle - currentOffset;
                if (angleCounts >= 2048) {
                    angleCounts -= 4096;
                } else if (angleCounts < -2048) {
                    angleCounts += 4096;
                }
                theta = angleCounts * angleResolution;
            }
        }

        // Actualizat neconditionat, astfel incat o eroare I2C invalideaza calibrarea.
        latestRawAngle.store(angleValid ? rawAngle : -1);

        // D. Calculul si filtrarea vitezei unghiulare.
        if (angleValid) {
            if (previousAngleValid) {
                float deltaTheta = theta - previousTheta;
                if (deltaTheta > (float)PI) {
                    deltaTheta -= 2.0f * (float)PI;
                } else if (deltaTheta < -(float)PI) {
                    deltaTheta += 2.0f * (float)PI;
                }

                omega = deltaTheta / Ts_angle;
                omegaFiltered = alpha * omega + (1.0f - alpha) * omegaFiltered;
            } else {
                omega = 0.0f;
                omegaFiltered = 0.0f;
            }
            previousTheta = theta;
            previousAngleValid = true;
        } else {
            omega = 0.0f;
            omegaFiltered = 0.0f;
            previousAngleValid = false;
        }

        // E. Preluarea datelor motorului la fiecare ciclu (mutex fara asteptare).
        if (xSemaphoreTake(positionMutex, 0) == pdTRUE) {
            motorSnapshot = motorData;
            xSemaphoreGive(positionMutex);
        }

        const int64_t now_us = esp_timer_get_time();
        if (motorSnapshot.positionValid &&
            (now_us - motorSnapshot.timestamp_us) > motorMaxAge_us) {
            motorSnapshot.position = NAN;
            motorSnapshot.positionValid = false;
            motorSnapshot.velocity = NAN;
            motorSnapshot.velocityValid = false;
        }

        // E2. Regulatorul PID de pozitie (50 Hz).
        if (angleCycles % positionLoopDivider == 0) {
            if (motorSnapshot.positionValid && motorSnapshot.velocityValid) {
                const float positionError = motorSnapshot.position - xRef;
                const float thetaPD =
                    -Kp_pos * positionError - Kd_pos * motorSnapshot.velocity;

                // Anti-windup cu clamping conditionat: permite dezsaturarea.
                // Ki_pos > 0 evita impartirea la zero la testarea cu Ki_pos = 0.
                if (testState.load() == ARMED && Ki_pos > 0.0f) {
                    const float unsat = thetaPD - Ki_pos * positionIntegral;
                    const bool pushingFurther =
                        (unsat >= thetaRef_max && positionError < 0.0f) ||
                        (unsat <= -thetaRef_max && positionError > 0.0f);
                    if (!pushingFurther) {
                        positionIntegral += positionError * Ts_position;
                    }
                    const float integralMax = thetaI_max / Ki_pos;
                    positionIntegral = constrain(positionIntegral, -integralMax, integralMax);
                } else {
                    positionIntegral = 0.0f;
                }

                thetaI = -Ki_pos * positionIntegral;
                thetaRef = constrain(thetaPD + thetaI, -thetaRef_max, thetaRef_max);
            } else {
                thetaRef = 0.0f;
                positionIntegral = 0.0f;
                thetaI = 0.0f;
            }
            positionCycles++;
        }

        // F. Verificarea protectiilor si a tranzitiilor de stare.
        if (!motorReady && xSemaphoreTake(motorReadySemaphore, 0) == pdTRUE) {
            motorReady = true;
        }

        const bool motorValid =
            motorSnapshot.positionValid &&
            motorSnapshot.velocityValid &&
            (now_us - motorSnapshot.timestamp_us) <= motorMaxAge_us;

        const bool positionAllowed =
            motorValid &&
            isPositionSafe(motorSnapshot.position, motorSnapshot.velocity);

        bool controlAllowed =
            motorReady &&
            driverReady.load() &&
            angleValid &&
            (fabsf(theta) <= theta_max) &&
            positionAllowed;

        if (!motorValid || !motorReady) {
            thetaRef = 0.0f;
        }

        if (testState.load() == ARM_REQUEST) {
            if (controlAllowed &&
                stopAcknowledged.load() &&
                fabsf(theta) <= thetaArm_max) {
                // armSeq creste inainte de CAS -> ARMED, astfel incat MotorTask
                // recunoaste o comanda pre-armare citita chiar in fereastra de tranzitie.
                const uint32_t nextSeq = armSeq.load() + 1;
                armSeq.store(nextSeq);

                int expected = ARM_REQUEST;
                if (testState.compare_exchange_strong(expected, ARMED)) {
                    currentArmSeq = nextSeq;
                    thetaSum = 0.0f;
                    thetaCount = 0;
                    thetaAvg = 0.0f;
                    stopLatencyPending.store(false);
                    // Reseteaza statisticile de jitter pentru noua rulare.
                    periodMin_us = LLONG_MAX;
                    periodMax_us = 0;
                    execMax_us = 0;
                }
            } else {
                testState.store(LOCKED);
            }
        }

        if (testState.load() == ARMED && !controlAllowed) {
            testState.store(LOCKED);
        }

        controlAllowed = controlAllowed && (testState.load() == ARMED);

        // G. Regulatorul PD de unghi (200 Hz) si integrarea acceleratiei in viteza.
        if (controlAllowed) {
            if (fabsf(theta) < thetaAvgMaxAngle) {
                thetaSum += theta;
                thetaCount++;
                thetaAvg = thetaSum / (float)thetaCount;
            }

            const float angleError = theta - thetaRef;
            acceleration = Kp_angle * angleError + Kd_angle * omegaFiltered;
            acceleration = constrain(acceleration, -a_max, a_max);

            vRef = constrain(vRef + acceleration * Ts_angle, -testVmax, testVmax);
        } else {
            acceleration = 0.0f;
            vRef = 0.0f;
        }

        // H. Transmiterea comenzii de viteza catre MotorTask.
        MotorCommand command = {
            vRef,
            controlAllowed,
            esp_timer_get_time(),
            currentArmSeq
        };
        xQueueOverwrite(motorQueue, &command);

        angleCycles++;

        // Masurarea stivei ramase doar in afara echilibrarii (1 Hz).
        if (!controlAllowed && (angleCycles % stackCheckControlDivider == 0)) {
            stackFreeControl.store((uint32_t)uxTaskGetStackHighWaterMark(nullptr));
        }

        // I. Actualizarea WCET-ului local si trimiterea telemetriei (10 Hz).
        const uint32_t exec_us = (uint32_t)(esp_timer_get_time() - currentTime);
        if (exec_us > execMax_us) {
            execMax_us = exec_us;
        }

        if (angleCycles % telemetryDivider == 0) {
            TimingData data = {
                angleCycles,
                positionCycles,
                dt,
                (periodMin_us == LLONG_MAX) ? 0 : periodMin_us,
                periodMax_us,
                execMax_us,
                missedCycles,
                rawAngle,
                currentOffset,
                theta,
                angleValid,
                omega,
                omegaFiltered,
                thetaRef,
                thetaI,
                thetaAvg,
                acceleration,
                vRef,
                controlAllowed,
                motorSnapshot,
                motorReady,
                testState.load(),
                appliedStep.load(),
                stopAcknowledged.load(),
                disableAcknowledged.load(),
                lastStopLatency_us.load()
            };
            xQueueOverwrite(telemetryQueue, &data);
        }

        // J. Mentinerea periodicitatii de 5 ms.
        if (xTaskDelayUntil(&lastWakeTime, period) == pdFALSE) {
            missedCycles++;
        }
    }
}
