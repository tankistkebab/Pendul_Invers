#include "tasks.h"
#include "shared.h"
#include "as5600.h"
#include "safety.h"

// ============================================================
// 8. CONTROL TASK - NUCLEUL 1
// ============================================================

// Task-ul principal al aplicatiei.
//
// Responsabilitati:
// - citirea senzorului AS5600;
// - calculul unghiului pendulului;
// - estimarea si filtrarea vitezei unghiulare;
// - executia regulatorului PD de pozitie (50 Hz);
// - executia regulatorului PD de unghi (200 Hz);
// - calculul vitezei de referinta a motorului;
// - verificarea conditiilor de functionare;
// - transmiterea datelor de diagnostic.
//
// Task-ul se executa periodic, la fiecare 5 ms.
void ControlTask(void *parameter) {

    // --------------------------------------------------------
    // 8.1. Initializarea temporizarii FreeRTOS
    // --------------------------------------------------------

    // Conversia perioadei de esantionare din ms in tick-uri RTOS.
    const TickType_t period = pdMS_TO_TICKS(Ts_angle_ms);

    // Momentul de referinta pentru planificarea periodica.
    TickType_t lastWakeTime = xTaskGetTickCount();

    // Contoare utilizate pentru monitorizarea executiei.
    uint32_t angleCycles = 0;
    uint32_t positionCycles = 0;
    uint32_t missedCycles = 0;

    // Momentul initial pentru masurarea perioadei reale [us].
    int64_t previousTime = esp_timer_get_time();

    // Afisarea nucleului pe care ruleaza task-ul.
    Serial.print("ControlTask ruleaza pe core: ");
    Serial.println(xPortGetCoreID());


    // --------------------------------------------------------
    // 8.2. Initializarea variabilelor de stare
    // --------------------------------------------------------

    // Variabile necesare calculului vitezei unghiulare.
    float previousTheta = 0.0f;
    float omega = 0.0f;
    float omegaFiltered = 0.0f;

    // Indica daca masuratoarea din iteratia precedenta este valida.
    bool previousAngleValid = false;

    // Unghiul de referinta pentru regulatorul PD de unghi.
    // Momentan este zero, corespunzator verticalei superioare.
    // Ulterior va fi calculat de regulatorul PD de pozitie.
    float thetaRef = 0.0f;

    // Starea integratorului de pozitie [m*s] si contributia lui
    // la unghiul de referinta [rad].
    float positionIntegral = 0.0f;
    float thetaI = 0.0f;

    // Media unghiului masurat pe durata echilibrarii [rad].
    // Cand caruciorul porneste si se opreste din repaus, media
    // acceleratiei este zero, deci media unghiului real este zero.
    // Media unghiului masurat este atunci eroarea de calibrare
    // a senzorului. Se reseteaza la fiecare armare si se pastreaza
    // dupa oprire, pentru a putea fi citita.
    float thetaSum = 0.0f;
    uint32_t thetaCount = 0;
    float thetaAvg = 0.0f;

    // Offsetul unghiului folosit efectiv (config.h sau valoarea
    // salvata cu comanda 'c'); citit la fiecare ciclu.
    int currentOffset = activeAngleOffset.load();

    // Acceleratia liniara calculata de regulator [m/s^2].
    float acceleration = 0.0f;

    // Viteza liniara de referinta obtinuta prin integrarea
    // acceleratiei [m/s].
    float vRef = 0.0f;

// Copie locala a datelor primite de la MotorTask.
MotorData motorSnapshot = {
    NAN,
    false,
    0,
    0,
    NAN,
    false,
    0.0f,
    false,
    0
};

// Indica daca MotorTask a finalizat initializarea.
bool motorReady = false;

    // --------------------------------------------------------
    // 8.3. Bucla periodica de control
    // --------------------------------------------------------

    for (;;) {

        // ----------------------------------------------------
        // A. Masurarea perioadei reale de executie
        // ----------------------------------------------------

        // Citirea timpului curent in microsecunde.
        int64_t currentTime = esp_timer_get_time();

        // Calculul intervalului dintre doua iteratii consecutive.
        int64_t dt = currentTime - previousTime;

        // Actualizarea timpului pentru iteratia urmatoare.
        previousTime = currentTime;


        // ----------------------------------------------------
        // B. Citirea senzorului AS5600
        // ----------------------------------------------------

        // Unghiul brut ocupa doi octeti in registrele AS5600.
        int rawAngle = readRegister(RAW_ANGLE_REG, 2);

        // Valoarea -1 indica faptul ca registrul de stare
        // nu a fost citit cu succes.
        int status = -1;

        if (rawAngle >= 0) {

            // Pastram numai cei 12 biti corespunzatori encoderului.
            rawAngle = rawAngle & 0x0FFF;

            // Citirea registrului de stare a magnetului.
            status = readRegister(STATUS_REG, 1);
        }


        // ----------------------------------------------------
        // C. Validarea si calibrarea unghiului
        // ----------------------------------------------------

        // Presupunem initial ca masuratoarea nu este valida.
        bool angleValid = false;

        // NAN permite diferentierea unei masuratori invalide
        // de o masuratoare reala egala cu zero.
        float theta = NAN;

        // Verificarea succesului comunicatiei I2C.
        if (rawAngle >= 0 && status >= 0) {

            // Extragerea bitilor de stare ai magnetului.
            bool magnetDetected  = status & 0x20;
            bool magnetTooWeak   = status & 0x10;
            bool magnetTooStrong = status & 0x08;

            // Masuratoarea este valida numai daca magnetul este
            // detectat si campul magnetic este corespunzator.
            angleValid = magnetDetected &&
                         !magnetTooWeak &&
                         !magnetTooStrong;

            // Valoarea bruta pentru calibrarea cu comanda 'c'.
            latestRawAngle.store(angleValid ? rawAngle : -1);

            if (angleValid) {

                // Offsetul curent (poate fi schimbat de comanda 'c'
                // numai in afara echilibrarii).
                currentOffset = activeAngleOffset.load();

                // Raportarea valorii encoderului la pozitia
                // verticala superioara a pendulului.
                int angleCounts = rawAngle - currentOffset;

                // Normalizarea in intervalul [-2048, 2047].
                // Se trateaza astfel caracterul circular
                // al masuratorii encoderului.
                if (angleCounts >= 2048) {
                    angleCounts -= 4096;
                }

                if (angleCounts < -2048) {
                    angleCounts += 4096;
                }

                // Conversia unghiului in radiani.
                // Domeniul rezultat este [-PI, PI).
                //
                // theta = 0  -> pendul vertical in sus
                // theta > 0  -> pendul inclinat spre dreapta
                // theta < 0  -> pendul inclinat spre stanga
                theta = angleCounts * angleResolution;
            }
        }


        // ----------------------------------------------------
        // D. Calculul si filtrarea vitezei unghiulare
        // ----------------------------------------------------

        if (angleValid) {

            // Derivarea necesita doua masuratori consecutive
            // valide ale unghiului.
            if (previousAngleValid) {

                // Diferenta dintre unghiul curent si cel anterior.
                float deltaTheta = theta - previousTheta;

                // Corectarea discontinuitatii de la +/- PI.
                // Se evita aparitia unor viteze unghiulare false
                // la trecerea pendulului prin verticala inferioara.
                if (deltaTheta > PI) {
                    deltaTheta -= 2.0f * PI;
                }

                if (deltaTheta < -PI) {
                    deltaTheta += 2.0f * PI;
                }

                // Derivarea numerica prin diferente finite:
                //
                // omega[k] = (theta[k] - theta[k-1]) / Ts
                //
                // Rezultatul este exprimat in rad/s.
                omega = deltaTheta / Ts_angle;

                // Filtru trece-jos discret de ordinul I:
                //
                // omega_f[k] = alpha * omega[k]
                //            + (1-alpha) * omega_f[k-1]
                //
                // Filtrul reduce zgomotul amplificat prin derivare.
                omegaFiltered = alpha * omega
                              + (1.0f - alpha) * omegaFiltered;

            } else {

                // Prima masuratoare valida sau prima masuratoare
                // dupa o eroare nu permite calculul derivatei.
                omega = 0.0f;
                omegaFiltered = 0.0f;
            }

            // Salvarea unghiului pentru iteratia urmatoare.
            previousTheta = theta;
            previousAngleValid = true;

        } else {

            // Resetarea estimatorului si a filtrului in cazul
            // unei erori de comunicatie sau de detectie a magnetului.
            omega = 0.0f;
            omegaFiltered = 0.0f;

            // Urmatoarea masuratoare valida va fi tratata
            // ca o prima masuratoare.
            previousAngleValid = false;
        }


        // ----------------------------------------------------
        // E. Regulatorul PD de pozitie - 50 Hz
        // ----------------------------------------------------

        // Regulatorul de pozitie se executa o data la fiecare
        // patru iteratii ale regulatorului de unghi:
        //
        // 4 * 5 ms = 20 ms.
        //
        // Atunci cand ambele regulatoare trebuie executate,
        // regulatorul de pozitie este calculat primul.
       // ------------------------------------------------------------
// E. Preluarea datelor motorului - la fiecare ciclu (5 ms)
// ------------------------------------------------------------

// Copia se reimprospateaza la fiecare iteratie, nu doar la 50 Hz.
// Altfel datele puteau ajunge la ~38 ms vechime inainte de
// urmatoarea copie, iar un singur mutex ocupat depasea
// motorMaxAge_us (40 ms) si bloca testul.

// Preluarea datelor motorului fara blocarea task-ului.
if (xSemaphoreTake(positionMutex, 0) == pdTRUE) {

    motorSnapshot = motorData;

    xSemaphoreGive(positionMutex);
}

// Daca mutex-ul este ocupat, se pastreaza copia anterioara
// (cel mult 5 ms mai veche). Verificarea vechimii invalideaza
// oricum datele expirate.


// Verificarea vechimii masuratorii.
if (motorSnapshot.positionValid) {

    int64_t age_us =
        esp_timer_get_time() - motorSnapshot.timestamp_us;

    if (age_us > motorMaxAge_us) {

        motorSnapshot.position = NAN;
        motorSnapshot.positionValid = false;

        motorSnapshot.velocity = NAN;
        motorSnapshot.velocityValid = false;
    }
}


// ------------------------------------------------------------
// E2. Regulatorul PD de pozitie - 50 Hz
// ------------------------------------------------------------

if (angleCycles % 4 == 0) {

    // --------------------------------------------------------
    // Calculul regulatorului PD de pozitie
    // --------------------------------------------------------

    if (motorSnapshot.positionValid &&
        motorSnapshot.velocityValid) {

        // Calculul erorii de pozitie [m].
        float positionError =
            motorSnapshot.position - xRef;

        // Componenta PD [rad].
        float thetaPD =
            -Kp_pos * positionError
            -Kd_pos * motorSnapshot.velocity;

        // Componenta integrala: se integreaza numai in starea ARMED
        // si numai cat timp referinta nu este saturata
        // (integrare conditionata, anti-windup).
        if (testState.load() == ARMED) {

            bool saturated =
                fabsf(thetaPD + thetaI) >= thetaRef_max;

            if (!saturated) {
                positionIntegral += positionError * Ts_position;
            }

            // Limitarea contributiei integratorului.
            const float integralMax = thetaI_max / Ki_pos;

            positionIntegral = constrain(
                positionIntegral,
                -integralMax,
                integralMax
            );

        } else {

            // In afara reglarii integratorul porneste de la zero.
            positionIntegral = 0.0f;
        }

        thetaI = -Ki_pos * positionIntegral;

        // Calculul unghiului de referinta [rad].
        thetaRef = thetaPD + thetaI;

        // Limitarea unghiului de referinta la +/- 3 grade.
        thetaRef = constrain(
            thetaRef,
            -thetaRef_max,
            thetaRef_max
        );

    } else {

        // Resetarea referintei si a integratorului
        // in cazul datelor invalide.
        thetaRef = 0.0f;
        positionIntegral = 0.0f;
        thetaI = 0.0f;
    }

    positionCycles++;
}

// ------------------------------------------------------------
// F. Verificarea domeniului de functionare
// ------------------------------------------------------------

// Verificarea finalizarii initializarii motorului.
if (!motorReady) {

    // Parametrul 0 evita blocarea task-ului de control.
    if (xSemaphoreTake(
            motorReadySemaphore,
            0
        ) == pdTRUE) {

        motorReady = true;
    }
}


// Verificarea validitatii si vechimii datelor motorului.
bool motorValid =
    motorSnapshot.positionValid &&
    motorSnapshot.velocityValid &&
    (esp_timer_get_time() -
     motorSnapshot.timestamp_us <= motorMaxAge_us);


// Reglarea este permisa numai daca:
// - initializarea motorului a fost finalizata;
// - masuratoarea AS5600 este valida;
// - abaterea unghiulara nu depaseste theta_max (~29 grade);
// - pozitia si viteza motorului sunt valide;
// - caruciorul se poate opri inainte de limita de cursa.
bool positionAllowed =
    motorValid &&
    isPositionSafe(motorSnapshot.position,
                   motorSnapshot.velocity);

bool controlAllowed =
    motorReady &&
    angleValid &&
    (fabsf(theta) <= theta_max) &&
    motorValid &&
    positionAllowed;


// Resetarea referintei in cazul datelor invalide.
if (!motorValid || !motorReady) {

    thetaRef = 0.0f;
}

// ------------------------------------------------------------
// Gestionarea armarii si protectiilor pentru test
// ------------------------------------------------------------

// Verificarea suplimentara a initializarii driverului.
controlAllowed =
    controlAllowed && driverReady.load();


// Tratarea solicitarii de armare.
if (testState.load() == ARM_REQUEST) {

    // Armarea este permisa numai aproape de verticala.
    if (controlAllowed &&
        fabsf(theta) <= thetaArm_max) {

        int expected = ARM_REQUEST;

        // Schimbam starea numai daca nu a intervenit
        // intre timp o comanda de oprire.
        if (testState.compare_exchange_strong(
                expected,
                ARMED)) {

            // O noua echilibrare: se reporneste media unghiului.
            thetaSum = 0.0f;
            thetaCount = 0;
        }

    } else {

        testState.store(LOCKED);
    }
}


// Verificarea continua a protectiilor.
// Verificarea continua a protectiilor.
if (testState.load() == ARMED) {

    if (!controlAllowed) {

        testState.store(LOCKED);
    }
}


// Reglarea efectiva necesita si armarea sistemului.
controlAllowed =
    controlAllowed &&
    testState.load() == ARMED;


        // ----------------------------------------------------
        // G. Regulatorul PD de unghi - 200 Hz
        // ----------------------------------------------------

        if (controlAllowed) {

            // Acumularea pentru media unghiului (fara caderile
            // finale, cand unghiul creste peste 5 grade).
            if (fabsf(theta) < 5.0f * PI / 180.0f) {
                thetaSum += theta;
                thetaCount++;
                thetaAvg = thetaSum / thetaCount;
            }

            // Calculul erorii unghiulare conform modelului Simulink.
            float angleError = theta - thetaRef;

            // Calculul acceleratiei liniare necesare stabilizarii:
            //
            // a = Kp * (theta - thetaRef) + Kd * omegaFiltered
            //
            // Componenta proportionala depinde de eroarea
            // unghiulara, iar componenta derivativa depinde
            // de viteza unghiulara filtrata.
            acceleration = Kp_angle * angleError
                         + Kd_angle * omegaFiltered;

            // Limitarea acceleratiei la intervalul [-a_max, a_max].
            acceleration = constrain(
                acceleration,
                -a_max,
                a_max
            );


            // ------------------------------------------------
            // H. Integrarea acceleratiei in viteza
            // ------------------------------------------------

            // Driverul motorului va primi o comanda de viteza.
            // Acceleratia este integrata discret pentru a obtine
            // viteza liniara de referinta:
            //
            // vRef[k] = vRef[k-1] + acceleration[k] * Ts
            vRef = vRef + acceleration * Ts_angle;

            // Limitarea vitezei la intervalul [-v_max, v_max].
            // Limitarea temporara a vitezei pentru test.
vRef = constrain(
    vRef,
    -testVmax,
    testVmax
);

        } else {

            // Reglarea este intrerupta daca pendulul depaseste
            // domeniul +/- theta_max sau daca senzorul
            // furnizeaza o masuratoare invalida.
            acceleration = 0.0f;

            // Resetarea integratorului de viteza.
            // Daca am reseta doar acceleratia, viteza ar ramane
            // la ultima valoare calculata.
            vRef = 0.0f;
        }

        // ------------------------------------------------------------
// Transmiterea comenzii de viteza catre MotorTask
// ------------------------------------------------------------

// Construirea structurii de comanda.
MotorCommand command = {

    vRef,
    controlAllowed,
    esp_timer_get_time()
};

// Transmiterea celei mai recente comenzi prin coada.
xQueueOverwrite(motorQueue, &command);


        // ----------------------------------------------------
        // I. Actualizarea contorului regulatorului de unghi
        // ----------------------------------------------------

        angleCycles++;


        // ----------------------------------------------------
        // J. Transmiterea datelor de diagnostic
        // ----------------------------------------------------

        // Datele sunt trimise o data la fiecare 20 de iteratii:
        //
        // 20 * 5 ms = 100 ms.
        //
        // Astfel, afisarea se realizeaza la 10 Hz, fara a incarca
        // inutil comunicatia Serial.
        if (angleCycles % 20 == 0) {

    TimingData data = {
    angleCycles,
    positionCycles,
    dt,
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
    motorReady
};

    xQueueOverwrite(telemetryQueue, &data);
}


        // ----------------------------------------------------
        // K. Mentinerea periodicitatii task-ului
        // ----------------------------------------------------

        // xTaskDelayUntil sincronizeaza executia task-ului
        // cu momentele periodice de activare.
        //
        // Daca functia returneaza pdFALSE, task-ul nu mai are
        // timp disponibil pentru asteptare pana la urmatorul
        // moment programat de activare.
        if (xTaskDelayUntil(&lastWakeTime, period) == pdFALSE) {

            // Incrementarea contorului de depasiri temporale.
            missedCycles++;
        }
    }
}
