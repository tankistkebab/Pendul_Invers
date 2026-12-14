// shared.h - structurile de date, starile aplicatiei si obiectele
// FreeRTOS comune task-urilor (definite in shared.cpp).
#pragma once

#include <Arduino.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "esp_timer.h"
#include <atomic>

#include "config.h"

// ============================================================
// 6. STRUCTURI DE DATE SI OBIECTE FREERTOS
// ============================================================

// Structura utilizata pentru transmiterea comenzilor
// de la ControlTask catre MotorTask.
struct MotorCommand {

    // Viteza liniara de referinta [m/s].
    float vRef;

    // Indica daca reglarea este permisa.
    bool controlAllowed;

    // Momentul generarii comenzii [us].
    int64_t timestamp_us;
};

// Structura utilizata pentru memorarea datelor motorului.
struct MotorData {

    // Pozitia liniara fata de originea initiala [m].
    float position;

    // Indica daca ultima masuratoare este valida.
    bool positionValid;

    // Durata citirii encoderului prin UART [us].
    uint32_t readTime_us;

    // Momentul receptionarii masuratorii valide [us].
    int64_t timestamp_us;

    // Viteza liniara estimata a caruciorului [m/s].
    float velocity;

    // Validitatea vitezei liniare estimate.
    bool velocityValid;

    // Viteza acceptata de MotorTask pentru testul logic.
float receivedVRef;

// Indica daca a fost receptionata o comanda recenta.
bool commandFresh;

    // Cicluri MotorTask care au depasit perioada de 20 ms.
    uint32_t missedCycles;
};

// Structura utilizata pentru transmiterea datelor de diagnostic
// de la ControlTask catre TelemetryTask printr-o coada FreeRTOS.
struct TimingData {

    // Informatii despre executia periodica a regulatoarelor.
    uint32_t angleCycles;       // Numar cicluri regulator unghi
    uint32_t positionCycles;    // Numar cicluri regulator pozitie
    int64_t period_us;          // Perioada reala masurata [us]
    uint32_t missedCycles;      // Cicluri fara timp disponibil de asteptare

    // Informatii furnizate de senzorul AS5600.
    int rawAngle;               // Valoarea bruta a encoderului
    int angleOffset;            // Offsetul folosit (config.h sau comanda 'c')
    float theta;                // Unghiul pendulului [rad]
    bool angleValid;            // Validitatea masuratorii

    // Viteza unghiulara a pendulului.
    float omega;                // Viteza unghiulara nefiltrata [rad/s]
    float omegaFiltered;        // Viteza unghiulara filtrata [rad/s]

    // Informatii despre regulatorul PD.
    float thetaRef;             // Unghiul de referinta [rad]
    float thetaI;               // Contributia integratorului de pozitie [rad]
    float thetaAvg;             // Media unghiului masurat in ARMED [rad]
    float acceleration;         // Acceleratia calculata [m/s^2]

    // Comanda de viteza si starea reglarii.
    float vRef;                 // Viteza liniara de referinta [m/s]
    bool controlAllowed;        // Indica daca reglarea este permisa

    // Informatii despre pozitia motorului.
    MotorData motor;

    // Indica daca initializarea motorului a fost confirmata.
bool motorReady;
};

// ============================================================
// STARI DE FUNCTIONARE PENTRU TESTUL MOTORULUI
// ============================================================

enum TestState {
    WAIT_ARM = 0,
    ARM_REQUEST = 1,
    ARMED = 2,
    LOCKED = 3,
    HOME_REQUEST = 4,   // ceruta revenirea la x = 0 (comanda 'h')
    HOMING = 5          // revenire lenta in bucla deschisa
};

// ------------------------------------------------------------
// Obiecte FreeRTOS si date comune (definite in shared.cpp)
// ------------------------------------------------------------

extern QueueHandle_t telemetryQueue;      // ControlTask -> TelemetryTask
extern SemaphoreHandle_t positionMutex;   // protejeaza motorData
extern QueueHandle_t motorQueue;          // ControlTask -> MotorTask
extern SemaphoreHandle_t motorReadySemaphore; // MotorTask -> ControlTask, la pornire
extern SemaphoreHandle_t commandSemaphore;    // receptie USB -> CommandTask

extern MotorData motorData;               // scrisa de MotorTask, citita de ControlTask

extern std::atomic<bool> zeroRequest;
extern std::atomic<int> activeAngleOffset;
extern std::atomic<int> latestRawAngle;

// Spatiul de nume si cheia din NVS pentru offsetul salvat.
#define NVS_NAMESPACE "pendul"
#define NVS_OFFSET_KEY "offset"
extern std::atomic<int> testState;
extern std::atomic<bool> driverReady;
extern std::atomic<bool> stopAcknowledged;
extern std::atomic<bool> disableAcknowledged;
extern std::atomic<int> appliedStep;
