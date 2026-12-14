// shared.cpp - definitiile obiectelor FreeRTOS si ale datelor comune.
#include "shared.h"

// Handle-ul cozii FreeRTOS utilizate pentru telemetrie.
QueueHandle_t telemetryQueue;

// Mutex pentru protejarea datelor comune ale motorului.
SemaphoreHandle_t positionMutex;

// Coada utilizata pentru transmiterea comenzilor motorului.
QueueHandle_t motorQueue;

// Semafor binar pentru sincronizarea initializarii.
SemaphoreHandle_t motorReadySemaphore;

// Semafor binar dat la sosirea datelor pe USB (Serial Monitor).
// CommandTask asteapta blocat pe el, fara interogare periodica.
SemaphoreHandle_t commandSemaphore;

// Date comune accesate de MotorTask si ControlTask.
// Initial nu avem nicio masuratoare valida.
MotorData motorData = {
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

// Cerere de memorare a originii in pozitia curenta (comanda 'z').
std::atomic<bool> zeroRequest{false};

// Offsetul unghiului folosit de ControlTask. Initial din config.h;
// la pornire se inlocuieste cu valoarea salvata in memoria flash
// (NVS), daca exista; se modifica cu comenzile 'c' si 'r'.
std::atomic<int> activeAngleOffset{angleOffset};

// Ultima valoare bruta valida a AS5600 (-1 daca masuratoarea
// este invalida). Scrisa de ControlTask, citita la comanda 'c'.
std::atomic<int> latestRawAngle{-1};

// Starea comuna accesata de task-urile de pe ambele nuclee.
std::atomic<int> testState{WAIT_ARM};

// Confirmarea initializarii driverului.
std::atomic<bool> driverReady{false};

// Indica daca ultima oprire a fost confirmata prin UART.
std::atomic<bool> stopAcknowledged{false};

// Confirmarea dezactivarii motorului.
std::atomic<bool> disableAcknowledged{false};

// Ultima treapta de viteza confirmata de driver.
std::atomic<int> appliedStep{0};
