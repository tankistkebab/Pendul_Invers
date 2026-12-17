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
#include <climits>

#include "config.h"

// Structura pentru transmiterea comenzilor de la ControlTask catre MotorTask.
struct MotorCommand {
    float vRef;             // Viteza liniara de referinta [m/s]
    bool controlAllowed;    // Indica daca reglarea este permisa
    int64_t timestamp_us;   // Momentul generarii comenzii [us]
    uint32_t armSeq;        // Identificatorul sesiunii de armare
};

// Structura pentru memorarea datelor motorului (protejata de positionMutex).
struct MotorData {
    float position;         // Pozitia liniara fata de origine [m]
    bool positionValid;     // Validitatea ultimei masuratori
    uint32_t readTime_us;   // Durata ultimei citiri encoder UART [us]
    int64_t timestamp_us;   // Momentul receptionarii masuratorii valide [us]
    float velocity;         // Viteza liniara estimata a caruciorului [m/s]
    bool velocityValid;     // Validitatea vitezei estimate
    float receivedVRef;     // Viteza acceptata de MotorTask [m/s]
    bool commandFresh;      // Indica daca comanda primita este recenta
    uint32_t missedCycles;  // Cicluri MotorTask care au depasit 20 ms
    uint32_t uartMin_us;    // Durata minima a unei citiri valide UART [us]
    uint32_t uartMax_us;    // Durata maxima a unei citiri valide UART [us]
    uint32_t execMax_us;    // Durata maxima a unui ciclu MotorTask [us]
};

// Snapshot complet de diagnostic trimis de ControlTask catre TelemetryTask.
struct TimingData {
    uint32_t angleCycles;       // Numar cicluri regulator unghi
    uint32_t positionCycles;    // Numar cicluri regulator pozitie
    int64_t period_us;          // Perioada reala masurata [us]
    int64_t periodMin_us;       // Perioada minima (resetata la armare) [us]
    int64_t periodMax_us;       // Perioada maxima (resetata la armare) [us]
    uint32_t execMax_us;        // Durata maxima de executie ControlTask [us]
    uint32_t missedCycles;      // Cicluri fara timp disponibil de asteptare

    int rawAngle;               // Valoarea bruta a encoderului AS5600
    int angleOffset;            // Offsetul folosit (config.h sau comanda 'c')
    float theta;                // Unghiul pendulului [rad]
    bool angleValid;            // Validitatea masuratorii

    float omega;                // Viteza unghiulara nefiltrata [rad/s]
    float omegaFiltered;        // Viteza unghiulara filtrata [rad/s]

    float thetaRef;             // Unghiul de referinta [rad]
    float thetaI;               // Contributia integratorului de pozitie [rad]
    float thetaAvg;             // Media unghiului masurat in ARMED [rad]
    float acceleration;         // Acceleratia calculata [m/s^2]

    float vRef;                 // Viteza liniara de referinta [m/s]
    bool controlAllowed;        // Indica daca reglarea este permisa

    MotorData motor;            // Copia datelor motorului
    bool motorReady;            // Initializarea motorului confirmata

    // Snapshot al starii atomice la momentul generarii pachetului.
    int state;
    int appliedStep;
    bool stopAcknowledged;
    bool disableAcknowledged;
    int32_t stopLatency_us;     // Ultima latenta 's' -> STOP ACK (-1 daca indisponibila)
};

// Starile aplicatiei.
enum TestState {
    WAIT_ARM = 0,
    ARM_REQUEST = 1,
    ARMED = 2,
    LOCKED = 3,
    HOME_REQUEST = 4,   // ceruta revenirea la x = 0 (comanda 'h')
    HOMING = 5          // revenire lenta in bucla inchisa de pozitie (on-off)
};

// Obiecte FreeRTOS si date comune (definite in shared.cpp).
extern QueueHandle_t telemetryQueue;        // ControlTask -> TelemetryTask
extern SemaphoreHandle_t positionMutex;     // protejeaza motorData
extern QueueHandle_t motorQueue;            // ControlTask -> MotorTask
extern SemaphoreHandle_t motorReadySemaphore; // MotorTask -> ControlTask, la pornire
extern SemaphoreHandle_t commandSemaphore;    // receptie USB -> CommandTask

extern MotorData motorData;                 // scrisa de MotorTask, citita de ControlTask

extern std::atomic<bool> zeroRequest;
extern std::atomic<int> zeroResult;         // 0 = niciunul, 1 = OK, -1 = refuzat
extern std::atomic<int> activeAngleOffset;
extern std::atomic<int> latestRawAngle;
extern std::atomic<uint32_t> armSeq;

// Spatiul de nume si cheia din NVS pentru offsetul salvat.
#define NVS_NAMESPACE "pendul"
#define NVS_OFFSET_KEY "offset"

extern std::atomic<int> testState;
extern std::atomic<bool> driverReady;
extern std::atomic<bool> stopAcknowledged;
extern std::atomic<bool> disableAcknowledged;
extern std::atomic<int> appliedStep;

// Masurarea latentei comenzii 's' (atomice pe 32 biti, fara blocare pe ESP32-S3).
extern std::atomic<uint32_t> stopRequestedAt_us;
extern std::atomic<bool> stopLatencyPending;
extern std::atomic<int32_t> lastStopLatency_us;

// Stiva minima ramasa raportata de uxTaskGetStackHighWaterMark [octeti].
extern std::atomic<uint32_t> stackFreeControl;
extern std::atomic<uint32_t> stackFreeMotor;
extern std::atomic<uint32_t> stackFreeCommand;
extern std::atomic<uint32_t> stackFreeTelemetry;
