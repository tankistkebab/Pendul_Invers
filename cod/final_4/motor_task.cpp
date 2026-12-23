#include "tasks.h"
#include "shared.h"
#include "mks_driver.h"
#include "safety.h"

// ============================================================
// MOTOR TASK - NUCLEUL 0
// ============================================================

// Task responsabil pentru comunicatia UART cu driverul.
//
// Responsabilitati:
// - citirea encoderului motorului;
// - memorarea pozitiei initiale;
// - calculul pozitiei liniare a caruciorului;
// - actualizarea structurii comune protejate prin mutex.
//
// Task-ul se executa periodic, la fiecare 20 ms.
void MotorTask(void *parameter) {

    // Afisarea nucleului pe care ruleaza task-ul.
    Serial.print("MotorTask ruleaza pe core: ");
    Serial.println(xPortGetCoreID());

    // Initializarea temporizarii FreeRTOS.
    const TickType_t period = pdMS_TO_TICKS(Ts_position_ms);

    TickType_t lastWakeTime = xTaskGetTickCount();

    // Numarul de cicluri care au depasit perioada.
    uint32_t missedCycles = 0;

    // Pozitia initiala a motorului.
    int64_t motorOffset = 0;

    // Indica daca originea a fost memorata.
    bool offsetInitialized = false;

    // Variabile pentru estimarea vitezei liniare.
float previousPosition = 0.0f;

int64_t previousTimestamp_us = 0;

bool previousPositionValid = false;

// Indica daca semnalul de initializare a fost transmis.
bool readySignaled = false;

// Indica daca motorul a fost activat prin UART.
bool motorEnabled = false;

// Momentul inceperii revenirii la origine [us].
int64_t homingStart_us = 0;

// |x| la inceputul revenirii, pentru detectarea sensului gresit [m].
float homingStartAbsX = 0.0f;

// Solicitarea opririi motorului la initializare.
requestMotorStop();

// Driverul este considerat initializat numai daca
// a confirmat comanda STOP.
driverReady.store(stopAcknowledged.load());

// Resincronizarea temporizarii dupa initializare.
lastWakeTime = xTaskGetTickCount();


    // --------------------------------------------------------
    // Bucla periodica a task-ului
    // --------------------------------------------------------

    for (;;) {

        // Variabile pentru citirea encoderului.
        int64_t motorPosition;

        // Prioritizarea opririi in cazul declansarii protectiei.
if (testState.load() == LOCKED &&
    !stopAcknowledged.load()) {

    requestMotorStop();
}

        // ----------------------------------------------------
        // Memorarea originii in pozitia curenta (comanda 'z')
        // ----------------------------------------------------

        // Permisa numai cu motorul oprit confirmat, in WAIT_ARM
        // sau LOCKED. Caruciorul se aduce manual la centru.
        if (zeroRequest.exchange(false)) {

            int st = testState.load();

            // compare_exchange: o comanda 'a', 'h' sau 's' primita
            // intre timp nu este suprascrisa.
            if ((st == WAIT_ARM || st == LOCKED) &&
                stopAcknowledged.load() &&
                testState.compare_exchange_strong(st, WAIT_ARM)) {

                // Urmatoarea citire valida devine noua origine.
                offsetInitialized = false;
                previousPositionValid = false;

                // Iesirea din LOCKED: se poate rearma cu 'a'.
                disableAcknowledged.store(false);

                Serial.println("\nOrigine resetata. Rearmare cu 'a'.");

            } else {

                Serial.println("\nResetare origine refuzata.");
            }
        }


        // ----------------------------------------------------
        // A. Citirea encoderului prin UART
        // ----------------------------------------------------

        // Masurarea duratei comunicatiei.
        int64_t startTime = esp_timer_get_time();

        bool positionValid = readMotorEncoder(motorPosition);

        int64_t endTime = esp_timer_get_time();

        uint32_t readTime = (uint32_t)(endTime - startTime);


        // ----------------------------------------------------
        // B. Initializarea datelor locale
        // ----------------------------------------------------

        // Daca citirea esueaza, pozitia ramane invalida.
MotorData measurement = {
    NAN,
    false,
    readTime,
    0,
    NAN,
    false,
    0.0f,
    false,
    0
};


        // ------------------------------------------------------------
// C. Calculul pozitiei si vitezei liniare
// ------------------------------------------------------------

if (positionValid) {

    // Prima masuratoare valida devine referinta.
    if (!offsetInitialized) {

        motorOffset = motorPosition;
        offsetInitialized = true;
    }

    // Diferenta fata de pozitia initiala.
    int64_t relativeCounts =
        motorPosition - motorOffset;

    // Calculul numarului relativ de rotatii.
    float motorRevolutions =
        (float)relativeCounts / motorEncoderCounts;

    // Conversia in deplasare liniara [m].
    measurement.position =
        -motorRevolutions * distancePerRev;

    measurement.positionValid = true;

    // Memorarea momentului masuratorii.
    measurement.timestamp_us = endTime;


    // --------------------------------------------------------
    // Estimarea vitezei liniare
    // --------------------------------------------------------

    // Derivarea necesita doua masuratori consecutive valide.
    if (previousPositionValid) {

        // Intervalul real dintre masuratori [us].
        int64_t dt_us =
            endTime - previousTimestamp_us;

        // Verificarea intervalului dintre masuratori.
        if (dt_us > 0 && dt_us <= motorMaxAge_us) {

            // Conversia intervalului in secunde.
            float dt = dt_us * 0.000001f;

            // Derivarea numerica a pozitiei.
            measurement.velocity =
                (measurement.position - previousPosition)
                / dt;

            measurement.velocityValid = true;
        }
    }

    // Salvarea datelor pentru iteratia urmatoare.
    previousPosition = measurement.position;

    previousTimestamp_us = endTime;

    previousPositionValid = true;

} else {

    // Resetarea estimatorului in cazul unei erori UART.
    previousPositionValid = false;
}

// ------------------------------------------------------------
// Receptionarea comenzii de viteza
// ------------------------------------------------------------

// Indica daca a fost receptionata o comanda utilizabila.
bool commandAccepted = false;

MotorCommand command;

// Preluarea celei mai recente comenzi, fara asteptare.
if (xQueueReceive(
        motorQueue,
        &command,
        0
    ) == pdTRUE) {

    // Calculul vechimii comenzii [us].
    int64_t commandAge_us =
        esp_timer_get_time() - command.timestamp_us;

    // Verificarea vechimii comenzii.
    measurement.commandFresh =
        commandAge_us >= 0 &&
        commandAge_us <= commandMaxAge_us;


    // Acceptarea comenzii numai daca toate conditiile
    // necesare sunt indeplinite.
    if (measurement.commandFresh &&
        command.controlAllowed &&
        measurement.positionValid &&
        measurement.velocityValid &&
        isPositionSafe(measurement.position,
                       measurement.velocity) &&
        isfinite(command.vRef)) {

        commandAccepted = true;

        measurement.receivedVRef = constrain(
    command.vRef,
    -testVmax,
    testVmax
);
    }
}

// ------------------------------------------------------------
// Actionarea motorului prin UART
// ------------------------------------------------------------

// Blocarea testului daca datele sau comanda sunt invalide.
if (testState.load() == ARMED &&
    !commandAccepted) {

    testState.store(LOCKED);
}


// Treapta de viteza solicitata, cu semn.
int speedStep = 0;


// Calculul treptei de viteza numai daca testul este armat.
if (testState.load() == ARMED &&
    commandAccepted) {

    // Conversia vitezei liniare in treapta de viteza.
    speedStep = (int)lroundf(
        measurement.receivedVRef / velocityResolution
    );

    // Limitarea treptei pentru test.
    speedStep = constrain(
        speedStep,
        -testMaxStep,
        testMaxStep
    );
}


// ------------------------------------------------------------
// Activarea si comandarea motorului
// ------------------------------------------------------------

if (testState.load() == ARMED &&
    speedStep != 0) {

    // Activarea motorului la prima comanda de miscare.
    if (!motorEnabled) {

        if (enableMotor(true)) {

            motorEnabled = true;

        } else {

            // Starea motorului nu mai este cunoscuta sigur.
            stopAcknowledged.store(false);

            testState.store(LOCKED);
        }
    }

    // Reverificarea vechimii comenzii dupa activarea motorului.
int64_t commandAgeAfterEnable_us =
    esp_timer_get_time() - command.timestamp_us;

if (commandAgeAfterEnable_us < 0 ||
    commandAgeAfterEnable_us > commandMaxAge_us) {

    testState.store(LOCKED);
}

    // Verificarea starii dupa comanda de activare.
    if (motorEnabled &&
        testState.load() == ARMED) {

        // Transmitem comanda numai daca treapta sau
        // sensul difera de ultima comanda confirmata.
        if (speedStep != appliedStep.load()) {

            // Sens pozitiv (x creste, spre dreapta) = scaderea valorii
            // encoderului (vezi semnul minus la calculul pozitiei).
            bool reverse = speedStep < 0;

            uint8_t speed = (uint8_t)abs(speedStep);

            // Motorul poate porni chiar daca raspunsul se pierde.
            stopAcknowledged.store(false);

            if (rotateMotor(reverse, speed)) {

                appliedStep.store(speedStep);

            } else {

                // Blocarea sistemului la eroare UART.
                testState.store(LOCKED);
            }
        }
    }
}


// ------------------------------------------------------------
// Revenirea automata la x = 0 (comanda 'h')
// ------------------------------------------------------------

// Pornirea revenirii: numai cu oprirea confirmata si pozitie valida.
if (testState.load() == HOME_REQUEST) {

    if (stopAcknowledged.load() &&
        measurement.positionValid &&
        fabsf(measurement.position) <= x_half) {

        if (enableMotor(true)) {

            motorEnabled = true;
            disableAcknowledged.store(false);

            homingStart_us = esp_timer_get_time();
            homingStartAbsX = fabsf(measurement.position);

            // Un 's' primit in timpul activarii (LOCKED) are
            // prioritate: revenirea nu mai porneste, iar motorul
            // este dezactivat de blocul LOCKED de mai jos.
            int expected = HOME_REQUEST;

            testState.compare_exchange_strong(expected, HOMING);

        } else {

            // Starea motorului nu mai este cunoscuta sigur.
            stopAcknowledged.store(false);
            testState.store(LOCKED);
        }

    } else {

        testState.store(LOCKED);
    }
}

// Deplasarea lenta catre origine, in bucla deschisa.
if (testState.load() == HOMING) {

    float x = measurement.position;

    bool homingFault =
        !measurement.positionValid ||
        fabsf(x) > x_half ||
        fabsf(x) > homingStartAbsX + homeWrongDirection ||
        esp_timer_get_time() - homingStart_us > homeTimeout_us;

    if (homingFault) {

        // Eroare UART, sens gresit, iesire din cursa sau timeout.
        testState.store(LOCKED);
        requestMotorStop();

    } else if (fabsf(x) <= homeTolerance) {

        // Originea a fost atinsa.
        requestMotorStop();

        if (stopAcknowledged.load()) {

            // Se poate rearma cu 'a' dupa ridicarea pendulului.
            // Un 's' primit intre timp ramane LOCKED.
            int expected = HOMING;

            testState.compare_exchange_strong(expected, WAIT_ARM);
        }

    } else {

        // Aceeasi conventie de semn ca in starea ARMED:
        // treapta pozitiva = viteza pozitiva = x creste.
        int step = (x > 0.0f) ? -homeStep : homeStep;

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


// ------------------------------------------------------------
// Oprirea motorului
// ------------------------------------------------------------

// Oprim motorul daca:
// - sistemul nu este nici armat, nici in revenire;
// - treapta calculata in starea ARMED este zero;
// - a aparut o eroare.
int stateNow = testState.load();

if ((stateNow != ARMED && stateNow != HOMING) ||
    (stateNow == ARMED && speedStep == 0)) {

    // Reincercam oprirea pana la confirmarea driverului.
    if (!stopAcknowledged.load()) {

        requestMotorStop();
    }

    // In aceasta stare nu mai acceptam viteza solicitata.
    measurement.receivedVRef = 0.0f;
}

// ------------------------------------------------------------
// Dezactivarea motorului dupa declansarea protectiei
// ------------------------------------------------------------

if (testState.load() == LOCKED &&
    stopAcknowledged.load() &&
    !disableAcknowledged.load()) {

    // Dezactivarea actionarii bobinelor motorului.
    bool disabled = enableMotor(false);

    disableAcknowledged.store(disabled);

    if (disabled) {
        motorEnabled = false;
    }
}

// ------------------------------------------------------------
// Driver alimentat dupa pornirea Arduino
// ------------------------------------------------------------

// Daca la pornire driverul nu avea alimentare (de exemplu,
// codul a fost incarcat cu intrerupatorul motorului oprit),
// prima oprire confirmata ulterior marcheaza driverul ca
// initializat. Fara aceasta, armarea ar fi refuzata pana la
// resetarea placii.
if (!driverReady.load() && stopAcknowledged.load()) {

    driverReady.store(true);
}

       // ------------------------------------------------------------
// D. Actualizarea datelor comune
// ------------------------------------------------------------

// Numarul de depasiri ale perioadei, pentru telemetrie.
measurement.missedCycles = missedCycles;

if (xSemaphoreTake(
        positionMutex,
        portMAX_DELAY
    ) == pdTRUE) {

    // Copierea datelor locale in structura globala.
    motorData = measurement;

    // Eliberarea imediata a mutex-ului.
    xSemaphoreGive(positionMutex);


    // --------------------------------------------------------
    // Semnalizarea finalizarii initializarii
    // --------------------------------------------------------

    // Semaforul este transmis o singura data, dupa obtinerea
    // unor masuratori valide de pozitie si viteza.
    if (!readySignaled &&
        measurement.positionValid &&
        measurement.velocityValid) {

        if (xSemaphoreGive(
                motorReadySemaphore
            ) == pdTRUE) {

            readySignaled = true;
        }
    }
}


        // ----------------------------------------------------
        // E. Mentinerea periodicitatii task-ului
        // ----------------------------------------------------

        // pdFALSE: ciclul a depasit perioada de 20 ms
        // (de exemplu, doua raspunsuri UART lipsa).
        if (xTaskDelayUntil(&lastWakeTime, period) == pdFALSE) {
            missedCycles++;
        }
    }
}
