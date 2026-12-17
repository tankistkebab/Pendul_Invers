#include "system_init.h"
#include <Wire.h>
#include <Preferences.h>

#include "shared.h"
#include "tasks.h"

// Initializeaza perifericele, obiectele FreeRTOS si task-urile.
// Returneaza false la prima eroare.
bool initSystem() {
    // 1. Comunicatia USB Serial (asteptare blocanta, nu busy-wait).
    Serial.begin(115200);
    vTaskDelay(pdMS_TO_TICKS(1500));

    // 2. Magistrala I2C pentru AS5600 (SDA = A4, SCL = A5).
    if (!Wire.begin()) {
        Serial.println("Eroare initializare I2C!");
        return false;
    }
    Wire.setClock(100000);
    Wire.setTimeOut(2);

    // 3. UART catre driverul MKS SERVO42C (RX = D0, TX = D1).
    Serial0.begin(UART_BAUD, SERIAL_8N1, D0, D1);
    Serial0.setTimeout(UART_TIMEOUT_MS);

    // 4. Citirea calibrarii unghiului salvate in NVS (comanda 'c').
    {
        Preferences prefs;
        if (prefs.begin(NVS_NAMESPACE, true)) {
            if (prefs.isKey(NVS_OFFSET_KEY)) {
                activeAngleOffset.store(prefs.getInt(NVS_OFFSET_KEY, angleOffset));
                Serial.printf("Offset unghi: %d (salvat cu 'c')\n",
                              activeAngleOffset.load());
            } else {
                Serial.printf("Offset unghi: %d (config.h)\n", angleOffset);
            }
            prefs.end();
        } else {
            Serial.printf("Offset unghi: %d (config.h)\n", angleOffset);
        }
    }

    // 5. Verificarea perioadelor FreeRTOS (multipli intregi de tick si raport 4:1).
    const TickType_t anglePeriod = pdMS_TO_TICKS(Ts_angle_ms);
    const TickType_t posPeriod = pdMS_TO_TICKS(Ts_position_ms);

    if (anglePeriod == 0 ||
        anglePeriod * 1000 != Ts_angle_ms * configTICK_RATE_HZ ||
        posPeriod == 0 ||
        posPeriod * 1000 != Ts_position_ms * configTICK_RATE_HZ ||
        Ts_position_ms % Ts_angle_ms != 0) {
        Serial.println("Perioade RTOS incompatibile!");
        return false;
    }

    // 6. Crearea obiectelor de sincronizare si comunicare.
    telemetryQueue = xQueueCreate(1, sizeof(TimingData));
    if (telemetryQueue == nullptr) {
        Serial.println("Eroare creare telemetryQueue!");
        return false;
    }

    positionMutex = xSemaphoreCreateMutex();
    if (positionMutex == nullptr) {
        Serial.println("Eroare creare positionMutex!");
        return false;
    }

    motorQueue = xQueueCreate(1, sizeof(MotorCommand));
    if (motorQueue == nullptr) {
        Serial.println("Eroare creare motorQueue!");
        return false;
    }

    motorReadySemaphore = xSemaphoreCreateBinary();
    if (motorReadySemaphore == nullptr) {
        Serial.println("Eroare creare motorReadySemaphore!");
        return false;
    }

    commandSemaphore = xSemaphoreCreateBinary();
    if (commandSemaphore == nullptr) {
        Serial.println("Eroare creare commandSemaphore!");
        return false;
    }

    // 7. Crearea task-urilor (CommandTask este creat ultimul).
    if (xTaskCreatePinnedToCore(MotorTask, "Motor", MOTOR_TASK_STACK,
                                nullptr, MOTOR_TASK_PRIO, nullptr,
                                MOTOR_TASK_CORE) != pdPASS) {
        Serial.println("Eroare creare MotorTask!");
        return false;
    }

    if (xTaskCreatePinnedToCore(ControlTask, "Control", CONTROL_TASK_STACK,
                                nullptr, CONTROL_TASK_PRIO, nullptr,
                                CONTROL_TASK_CORE) != pdPASS) {
        Serial.println("Eroare creare ControlTask!");
        return false;
    }

    if (xTaskCreatePinnedToCore(TelemetryTask, "Telemetry", TELEMETRY_TASK_STACK,
                                nullptr, TELEMETRY_TASK_PRIO, nullptr,
                                TELEMETRY_TASK_CORE) != pdPASS) {
        Serial.println("Eroare creare TelemetryTask!");
        return false;
    }

    Serial.onEvent(ARDUINO_USB_CDC_RX_EVENT, onUsbReceive);
    // Daca au sosit deja caractere in timpul intarzierii initiale de 1,5 s.
    if (Serial.available()) {
        xSemaphoreGive(commandSemaphore);
    }

    if (xTaskCreatePinnedToCore(CommandTask, "Command", COMMAND_TASK_STACK,
                                nullptr, COMMAND_TASK_PRIO, nullptr,
                                COMMAND_TASK_CORE) != pdPASS) {
        Serial.println("Eroare creare CommandTask!");
        return false;
    }

    Serial.println(
        "Comenzi: a = armare | s = oprire | "
        "h = revenire la x=0 (din LOCKED) | "
        "z = origine in pozitia curenta | "
        "c = calibrare unghi (pendul vertical, se salveaza) | "
        "r = sterge calibrarea salvata");

    return true;
}
