#include "tasks.h"
#include "shared.h"
#include "mks_driver.h"
#include "safety.h"

// Task responsabil pentru comunicatia UART cu driverul (nucleul 0, prio 3, 20 ms / 50 Hz).
// Este proprietarul unic al Serial0 si nu scrie pe USB (Serial) in bucla periodica.
void MotorTask(void *parameter) {
    (void)parameter;

    Serial.printf("MotorTask ruleaza pe core: %d\n", xPortGetCoreID());
    stackFreeMotor.store((uint32_t)uxTaskGetStackHighWaterMark(nullptr));

    const TickType_t period = pdMS_TO_TICKS(Ts_position_ms);

    uint32_t missedCycles = 0;
    uint32_t loopCycles = 0;
    uint32_t uartMin_us = UINT32_MAX;
    uint32_t uartMax_us = 0;
    uint32_t execMax_us = 0;

    int64_t motorOffset = 0;
    bool offsetInitialized = false;

    float previousPosition = 0.0f;
    int64_t previousTimestamp_us = 0;
    bool previousPositionValid = false;

    bool readySignaled = false;
    bool motorEnabled = false;
    uint32_t pendingArmSeq = 0;

    int64_t homingStart_us = 0;
    float homingMinAbsX = 0.0f;

    // Oprire initiala: driverul devine gata abia dupa confirmarea STOP.
    requestMotorStop();
    driverReady.store(stopAcknowledged.load());

    TickType_t lastWakeTime = xTaskGetTickCount();

    for (;;) {
        const int64_t cycleStart_us = esp_timer_get_time();
        bool stopAttempted = false;
        bool uartFailed = false;

        // 1. Oprire prioritara in LOCKED.
        if (testState.load() == LOCKED) {
            if (!stopAcknowledged.load()) {
                requestMotorStop();
                stopAttempted = true;
                if (!stopAcknowledged.load()) {
                    // Evita 3 timeout-uri UART (~32 ms) in acelasi ciclu cand
                    // driverul nu este alimentat sau nu raspunde.
                    uartFailed = true;
                }
            } else {
                // Oprirea era deja confirmata (ex. 's' apasat in repaus).
                stopLatencyPending.store(false);
            }
        }

        // 2. Memorarea originii in pozitia curenta (comanda 'z').
        // Dezactivarea bobinelor este asigurata uniform de blocul LOCKED/WAIT_ARM de mai jos.
        if (zeroRequest.exchange(false)) {
            int st = testState.load();
            if ((st == WAIT_ARM || st == LOCKED) &&
                stopAcknowledged.load() &&
                testState.compare_exchange_strong(st, WAIT_ARM)) {
                offsetInitialized = false;
                previousPositionValid = false;
                zeroResult.store(1);
            } else {
                zeroResult.store(-1);
            }
        }

        // 3. Citirea encoderului prin UART (omisa daca STOP tocmai a expirat).
        int64_t motorPosition = 0;
        bool positionValid = false;
        int64_t endTime = 0;
        uint32_t readTime = 0;

        if (!uartFailed) {
            const int64_t startTime = esp_timer_get_time();
            positionValid = readMotorEncoder(motorPosition);
            endTime = esp_timer_get_time();
            readTime = (uint32_t)(endTime - startTime);

            if (positionValid) {
                if (readTime < uartMin_us) {
                    uartMin_us = readTime;
                }
                if (readTime > uartMax_us) {
                    uartMax_us = readTime;
                }
            } else {
                // Pierderea comunicatiei: la revenire trebuie reconfirmate STOP si dezactivarea.
                stopAcknowledged.store(false);
                disableAcknowledged.store(false);
            }
        }

        MotorData measurement = {
            NAN, false, readTime, 0, NAN, false, 0.0f, false, 0,
            (uartMin_us == UINT32_MAX) ? 0 : uartMin_us,
            uartMax_us,
            execMax_us
        };

        // 4. Calculul pozitiei si vitezei liniare.
        if (positionValid) {
            if (!offsetInitialized) {
                motorOffset = motorPosition;
                offsetInitialized = true;
            }

            const int64_t relativeCounts = motorPosition - motorOffset;
            const float motorRevolutions = (float)relativeCounts / motorEncoderCounts;
            // Semnul minus aliniaza sensul pozitiv al lui x spre dreapta.
            measurement.position = -motorRevolutions * distancePerRev;
            measurement.positionValid = true;
            measurement.timestamp_us = endTime;

            if (previousPositionValid) {
                const int64_t dt_us = endTime - previousTimestamp_us;
                if (dt_us > 0 && dt_us <= motorMaxAge_us) {
                    const float dt = dt_us * 0.000001f;
                    measurement.velocity = (measurement.position - previousPosition) / dt;
                    measurement.velocityValid = true;
                }
            }

            previousPosition = measurement.position;
            previousTimestamp_us = endTime;
            previousPositionValid = true;
        } else {
            previousPositionValid = false;
        }

        // 5. Preluarea celei mai recente comenzi de viteza (fara asteptare).
        bool commandReceived = false;
        bool commandAccepted = false;
        MotorCommand command = { 0.0f, false, 0, 0 };

        if (xQueueReceive(motorQueue, &command, 0) == pdTRUE) {
            commandReceived = true;
            const int64_t commandAge_us = esp_timer_get_time() - command.timestamp_us;
            measurement.commandFresh =
                (commandAge_us >= 0) && (commandAge_us <= commandMaxAge_us);

            if (measurement.commandFresh &&
                command.controlAllowed &&
                measurement.positionValid &&
                measurement.velocityValid &&
                isPositionSafe(measurement.position, measurement.velocity) &&
                isfinite(command.vRef)) {
                commandAccepted = true;
                measurement.receivedVRef = constrain(command.vRef, -testVmax, testVmax);
            }
        }

        // 6. Verificarea starii ARMED si protectia impotriva cursei la armare.
        if (testState.load() == ARMED && !commandAccepted) {
            const uint32_t currentArm = armSeq.load();
            const bool preArmPacket =
                commandReceived &&
                !command.controlAllowed &&
                (command.armSeq != currentArm) &&
                (currentArm != pendingArmSeq);
            if (preArmPacket) {
                // Comanda citita apartine ciclului imediat anterior armarii pe nucleul 1;
                // toleram un singur ciclu cu motorul oprit (speedStep = 0).
                pendingArmSeq = currentArm;
            } else {
                testState.store(LOCKED);
            }
        } else if (commandAccepted) {
            pendingArmSeq = 0;
        }

        int speedStep = 0;
        if (testState.load() == ARMED && commandAccepted) {
            speedStep = (int)lroundf(measurement.receivedVRef / velocityResolution);
            speedStep = constrain(speedStep, -testMaxStep, testMaxStep);
        }

        // 7. Activarea si comandarea motorului in ARMED.
        if (testState.load() == ARMED && speedStep != 0) {
            if (!motorEnabled) {
                if (enableMotor(true)) {
                    motorEnabled = true;
                    disableAcknowledged.store(false);
                } else {
                    stopAcknowledged.store(false);
                    disableAcknowledged.store(false);
                    testState.store(LOCKED);
                }
            }

            const int64_t commandAgeAfterEnable_us =
                esp_timer_get_time() - command.timestamp_us;
            if (commandAgeAfterEnable_us < 0 ||
                commandAgeAfterEnable_us > commandMaxAge_us) {
                testState.store(LOCKED);
            }

            if (motorEnabled && testState.load() == ARMED &&
                speedStep != appliedStep.load()) {
                // Sens pozitiv x (spre dreapta) = scaderea valorii encoderului.
                const bool reverse = speedStep < 0;
                const uint8_t speed = (uint8_t)abs(speedStep);

                stopAcknowledged.store(false);
                if (rotateMotor(reverse, speed)) {
                    appliedStep.store(speedStep);
                } else {
                    testState.store(LOCKED);
                }
            }
        }

        // 8. Revenirea automata la x = 0 (comanda 'h', bucla inchisa on-off pe pozitie).
        if (testState.load() == HOME_REQUEST) {
            if (stopAcknowledged.load() &&
                measurement.positionValid &&
                fabsf(measurement.position) <= x_half) {
                if (enableMotor(true)) {
                    motorEnabled = true;
                    disableAcknowledged.store(false);
                    homingStart_us = esp_timer_get_time();
                    homingMinAbsX = fabsf(measurement.position);

                    int expected = HOME_REQUEST;
                    testState.compare_exchange_strong(expected, HOMING);
                } else {
                    stopAcknowledged.store(false);
                    disableAcknowledged.store(false);
                    testState.store(LOCKED);
                }
            } else {
                testState.store(LOCKED);
            }
        }

        if (testState.load() == HOMING) {
            const float x = measurement.position;
            const float absX = fabsf(x);
            if (measurement.positionValid && absX < homingMinAbsX) {
                homingMinAbsX = absX;
            }

            const bool homingFault =
                !measurement.positionValid ||
                (absX > x_half) ||
                (absX > homingMinAbsX + homeWrongDirection) ||
                ((esp_timer_get_time() - homingStart_us) > homeTimeout_us);

            if (homingFault) {
                testState.store(LOCKED);
                if (!stopAttempted) {
                    requestMotorStop();
                    stopAttempted = true;
                }
            } else if (absX <= homeTolerance) {
                if (!stopAttempted) {
                    requestMotorStop();
                    stopAttempted = true;
                }
                if (stopAcknowledged.load()) {
                    int expected = HOMING;
                    testState.compare_exchange_strong(expected, WAIT_ARM);
                }
            } else {
                const int step = (x > 0.0f) ? -homeStep : homeStep;
                if (step != appliedStep.load()) {
                    stopAcknowledged.store(false);
                    if (rotateMotor(step < 0, (uint8_t)abs(step))) {
                        appliedStep.store(step);
                    } else {
                        testState.store(LOCKED);
                    }
                }
            }
        }

        // 9. Oprirea motorului (cel mult o incercare STOP pe ciclu).
        int stateNow = testState.load();
        if ((stateNow != ARMED && stateNow != HOMING) ||
            (stateNow == ARMED && speedStep == 0)) {
            if (!stopAcknowledged.load() && !stopAttempted) {
                requestMotorStop();
                stopAttempted = true;
            }
            measurement.receivedVRef = 0.0f;
        }

        // 10. Dezactivarea bobinelor in LOCKED si WAIT_ARM (comportament uniform).
        stateNow = testState.load();
        if ((stateNow == LOCKED || stateNow == WAIT_ARM) &&
            stopAcknowledged.load() &&
            !disableAcknowledged.load() &&
            !uartFailed) {
            const bool disabled = enableMotor(false);
            disableAcknowledged.store(disabled);
            if (disabled) {
                motorEnabled = false;
            }
        }

        // 11. Driver alimentat dupa pornirea placii.
        if (!driverReady.load() && stopAcknowledged.load()) {
            driverReady.store(true);
        }

        // 12. Actualizarea datelor comune si semnalizarea initializarii.
        const uint32_t exec_us = (uint32_t)(esp_timer_get_time() - cycleStart_us);
        if (exec_us > execMax_us) {
            execMax_us = exec_us;
        }
        measurement.execMax_us = execMax_us;
        measurement.missedCycles = missedCycles;

        if (xSemaphoreTake(positionMutex, portMAX_DELAY) == pdTRUE) {
            motorData = measurement;
            xSemaphoreGive(positionMutex);

            if (!readySignaled &&
                measurement.positionValid &&
                measurement.velocityValid &&
                xSemaphoreGive(motorReadySemaphore) == pdTRUE) {
                readySignaled = true;
            }
        }

        loopCycles++;
        if ((stateNow == WAIT_ARM || stateNow == LOCKED) &&
            (loopCycles % stackCheckMotorDivider == 0)) {
            stackFreeMotor.store((uint32_t)uxTaskGetStackHighWaterMark(nullptr));
        }

        // 13. Mentinerea periodicitatii de 20 ms.
        if (xTaskDelayUntil(&lastWakeTime, period) == pdFALSE) {
            missedCycles++;
        }
    }
}
