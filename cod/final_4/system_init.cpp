#include "system_init.h"
#include <Wire.h>

#include "shared.h"
#include <Preferences.h>
#include "tasks.h"

// ============================================================
// 10. INITIALIZAREA SISTEMULUI
// ============================================================

// Initializeaza perifericele, obiectele FreeRTOS si task-urile.
// Returneaza false la prima eroare.
bool initSystem() {

    // --------------------------------------------------------
    // 10.1. Initializarea comunicatiei Serial
    // --------------------------------------------------------

    Serial.begin(115200);

    // Timp necesar initializarii comunicatiei cu calculatorul
    // (asteptare blocanta, nu busy-wait).
    vTaskDelay(pdMS_TO_TICKS(1500));


    // --------------------------------------------------------
    // 10.2. Initializarea comunicatiei I2C
    // --------------------------------------------------------

    // Se utilizeaza pinii I2C impliciti ai Arduino Nano ESP32:
    //
    // SDA - A4
    // SCL - A5
    //
    // Daca initializarea esueaza, task-urile nu sunt create.
    if (!Wire.begin()) {
        Serial.println("Eroare initializare I2C!");
        return false;
    }

    // Frecventa magistralei I2C [Hz].
    Wire.setClock(100000);

    // Limitarea timpului de asteptare pentru operatiile I2C.
    // Se reduce astfel riscul blocarii task-ului de control
    // in cazul unei erori de comunicatie.
    Wire.setTimeOut(2);

    // Initializare comunicatie UART cu driverul.
//
// RX = D0
// TX = D1
Serial0.begin(UART_BAUD, SERIAL_8N1, D0, D1);

// Timpul maxim de asteptare blocanta a raspunsului driverului.
Serial0.setTimeout(UART_TIMEOUT_MS);


    // --------------------------------------------------------
    // 10.2b. Citirea calibrarii unghiului salvate (comanda 'c')
    // --------------------------------------------------------

    // Daca exista un offset salvat in NVS, el are prioritate fata
    // de angleOffset din config.h. Comanda 'r' il sterge.
    {
        Preferences prefs;

        if (prefs.begin(NVS_NAMESPACE, true) &&
            prefs.isKey(NVS_OFFSET_KEY)) {

            activeAngleOffset.store(
                prefs.getInt(NVS_OFFSET_KEY, angleOffset));

            Serial.printf("Offset unghi: %d (salvat cu 'c')\n",
                          activeAngleOffset.load());
        } else {

            Serial.printf("Offset unghi: %d (config.h)\n",
                          angleOffset);
        }

        prefs.end();
    }


    // --------------------------------------------------------
    // 10.3. Verificarea perioadei FreeRTOS
    // --------------------------------------------------------

    // Conversia perioadei regulatorului de unghi in tick-uri.
    const TickType_t period = pdMS_TO_TICKS(Ts_angle_ms);

    // Verificam daca perioada de 5 ms poate fi reprezentata
    // exact printr-un numar intreg de tick-uri FreeRTOS.
    //
    // Daca perioada nu este compatibila cu frecventa tick-ului,
    // task-urile nu sunt create.
    if (period == 0 ||
        period * 1000 != Ts_angle_ms * configTICK_RATE_HZ) {

        Serial.println("Perioada RTOS incompatibila!");
        return false;
    }


    // --------------------------------------------------------
    // 10.4. Crearea cozii de telemetrie
    // --------------------------------------------------------

    // Coada retine o singura structura TimingData.
    // Se pastreaza astfel cele mai recente date de diagnostic.
    telemetryQueue = xQueueCreate(1, sizeof(TimingData));

    // Verificarea alocarii memoriei pentru coada.
    if (telemetryQueue == nullptr) {

        Serial.println("Eroare creare queue!");
        return false;
    }

    // Crearea mutex-ului pentru datele comune ale motorului.
positionMutex = xSemaphoreCreateMutex();

// Verificarea crearii mutex-ului.
if (positionMutex == nullptr) {

    Serial.println("Eroare creare mutex!");
    return false;
}

// ------------------------------------------------------------
// Crearea cozii pentru comenzile motorului
// ------------------------------------------------------------

// Coada pastreaza numai cea mai recenta comanda.
motorQueue = xQueueCreate(
    1,
    sizeof(MotorCommand)
);

if (motorQueue == nullptr) {

    Serial.println("Eroare creare motorQueue!");

    return false;
}


// ------------------------------------------------------------
// Crearea semaforului binar pentru initializare
// ------------------------------------------------------------

motorReadySemaphore = xSemaphoreCreateBinary();

if (motorReadySemaphore == nullptr) {

    Serial.println("Eroare creare semafor!");

    return false;
}

// Crearea task-ului responsabil pentru comunicatia UART.
if (xTaskCreatePinnedToCore(
        MotorTask,      // Functia executata
        "Motor",        // Numele task-ului
        4096,           // Dimensiunea stivei [bytes]
        nullptr,        // Parametri
        3,              // Prioritate
        nullptr,        // Handle
        0               // Nucleu
    ) != pdPASS) {

    Serial.println("Eroare creare MotorTask!");
    return false;
}


    // --------------------------------------------------------
    // 10.5. Crearea task-ului de control
    // --------------------------------------------------------

    // ControlTask ruleaza pe nucleul 1 si are prioritate
    // mai mare decat task-ul de telemetrie.
    if (xTaskCreatePinnedToCore(
        ControlTask,     // Functia executata de task
        "Control",       // Numele task-ului
        4096,            // Dimensiunea stivei [bytes]
        nullptr,         // Parametrii transmisi task-ului
        4,               // Prioritatea task-ului
        nullptr,         // Handle-ul task-ului (neutilizat)
        1                // Nucleul de executie
    ) != pdPASS) {

        Serial.println("Eroare creare ControlTask!");
        return false;
    }


    // --------------------------------------------------------
    // 10.6. Crearea task-ului de telemetrie
    // --------------------------------------------------------

    // TelemetryTask ruleaza pe nucleul 0.
    // Prioritatea sa este mai mica, deoarece afisarea datelor
    // nu reprezinta o operatie critica in timp real.
    if (xTaskCreatePinnedToCore(
        TelemetryTask,   // Functia executata de task
        "Telemetry",     // Numele task-ului
        4096,            // Dimensiunea stivei [bytes]
        nullptr,         // Parametrii transmisi task-ului
        1,               // Prioritatea task-ului
        nullptr,         // Handle-ul task-ului (neutilizat)
        0                // Nucleul de executie
    ) != pdPASS) {

        Serial.println("Eroare creare TelemetryTask!");
        return false;
    }


    // --------------------------------------------------------
    // 10.7. Crearea task-ului de comenzi
    // --------------------------------------------------------

    // Semaforul pentru comenzi si legarea lui de evenimentul USB RX.
    commandSemaphore = xSemaphoreCreateBinary();

    if (commandSemaphore == nullptr) {

        Serial.println("Eroare creare semafor comenzi!");
        return false;
    }

    Serial.onEvent(ARDUINO_USB_CDC_RX_EVENT, onUsbReceive);

    // Creat ultimul: armarea devine posibila numai dupa ce
    // toate celelalte obiecte si task-uri au fost create.
    if (xTaskCreatePinnedToCore(
        CommandTask,     // Functia executata de task
        "Command",       // Numele task-ului
        4096,            // Dimensiunea stivei [bytes]
        nullptr,         // Parametrii transmisi task-ului
        2,               // Prioritatea task-ului
        nullptr,         // Handle-ul task-ului (neutilizat)
        0                // Nucleul de executie
    ) != pdPASS) {

        Serial.println("Eroare creare CommandTask!");
        return false;
    }

    Serial.println(
        "Comenzi: a = armare | s = oprire | "
        "h = revenire la x=0 (din LOCKED) | "
        "z = origine in pozitia curenta | "
        "c = calibrare unghi (pendul tinut vertical, se salveaza) | "
        "r = sterge calibrarea salvata");

    return true;
}
