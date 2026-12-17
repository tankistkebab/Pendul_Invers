// final_4.ino - aplicatia FreeRTOS pentru pendulul invers pe carucior.
// Arduino Nano ESP32, AS5600 (I2C), MKS SERVO42C (UART, D0/D1).
//
// Codul este impartit pe module (tab-uri in Arduino IDE):
//   config.h            parametrii aplicatiei
//   shared.h/.cpp       structuri, stari, cozi, mutex, semafoare, atomice
//   as5600.h/.cpp       citirea senzorului de unghi
//   mks_driver.h/.cpp   protocolul UART cu driverul motorului
//   safety.h/.cpp       limita de cursa, numele starilor
//   control_task.cpp    ControlTask  (nucleul 1, 5 ms)
//   motor_task.cpp      MotorTask    (nucleul 0, 20 ms)
//   command_task.cpp    CommandTask  (nucleul 0, comenzi a/s/h/z/c/r)
//   telemetry_task.cpp  TelemetryTask (nucleul 0, afisare)
//   system_init.h/.cpp  initSystem()
//
// Istoric: derivat din final_3 (7 dec 2026): theta_max calculat din a_max,
// limite de cursa cu distanta de franare, comenzile h si z, rearmare fara
// reset, comenzile in CommandTask, fara busy-wait (UART blocant cu timeout,
// CommandTask deblocat de evenimentul USB). Impartit pe module; eliminate
// diagnosticul ENCODER JUMP si codul nefolosit; MotorTask numara depasirile.
#include <Arduino.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "system_init.h"

// ============================================================
// 11. PORNIREA SISTEMULUI SI BUCLA ARDUINO
// ============================================================

// Arduino executa setup() si loop() intr-un task FreeRTOS creat
// automat (loopTask, nucleul 1, prioritatea 1).
void setup() {

    if (!initSystem()) {

        // Task-urile deja create raman in stare sigura: motor
        // oprit, sistem nearmat. CommandTask este creat ultimul,
        // deci armarea nu este posibila.
        Serial.println("Initializare esuata. Armarea este dezactivata.");
    }
}


// Toata aplicatia ruleaza in task-uri, deci loopTask nu mai
// are niciun rol. Se blocheaza pe durata maxima posibila,
// fara sa consume timp de procesor: nucleul 1 ramane practic
// numai pentru ControlTask.
//
// portMAX_DELAY la 1000 Hz inseamna ~49 de zile; dupa aceea
// Arduino apeleaza din nou loop(), care se blocheaza din nou.
void loop() {

    vTaskDelay(portMAX_DELAY);
}
