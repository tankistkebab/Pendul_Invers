#include "tasks.h"
#include "shared.h"
#include <Preferences.h>

// ============================================================
// 9B. COMMAND TASK - NUCLEUL 0
// ============================================================

// Task responsabil pentru comenzile primite din Serial Monitor.
// Inlocuieste functia loop(): toata aplicatia ruleaza in
// task-uri FreeRTOS create explicit.
//
// Ruleaza pe nucleul 0, impreuna cu celelalte comunicatii
// (UART cu driverul, USB cu calculatorul), astfel incat
// nucleul 1 ramane dedicat buclei de control.
//
// Prioritatea 2 este mai mare decat a telemetriei, pentru ca
// o comanda de oprire 's' sa nu astepte dupa afisare.
void CommandTask(void *parameter) {

    // Afisarea nucleului pe care ruleaza task-ul.
    Serial.print("CommandTask ruleaza pe core: ");
    Serial.println(xPortGetCoreID());

    for (;;) {

        // Asteptare blocanta pana la sosirea datelor pe USB.
        // Semaforul este dat de onUsbReceive (evenimentul RX).
        xSemaphoreTake(commandSemaphore, portMAX_DELAY);

        // Prelucrarea tuturor caracterelor primite (buffer finit).
        while (Serial.available()) {

            char command = Serial.read();

            // Solicitarea armarii testului.
            if (command == 'a') {

                int expected = WAIT_ARM;

                testState.compare_exchange_strong(
                    expected,
                    ARM_REQUEST
                );
            }

            // Solicitarea manuala a opririi.
            if (command == 's') {

                testState.store(LOCKED);
            }

            // Revenirea automata la x = 0, permisa numai din LOCKED.
            if (command == 'h') {

                int expected = LOCKED;

                testState.compare_exchange_strong(
                    expected,
                    HOME_REQUEST
                );
            }

            // Memorarea originii in pozitia curenta.
            // Caruciorul se aduce manual la centru inainte.
            if (command == 'z') {

                zeroRequest.store(true);
            }

            // Calibrarea unghiului: pozitia curenta a pendulului
            // devine theta = 0. Pendulul se tine vertical (nivela
            // telefonului). Offsetul nou se salveaza in memoria
            // flash (NVS) si se pastreaza dupa reset.
            //
            // Nu se accepta in timpul echilibrarii. Armarea trece
            // tot prin acest task, deci starea nu se poate schimba
            // in ARMED intre verificare si salvare.
            if (command == 'c') {

                int state = testState.load();
                int raw = latestRawAngle.load();

                if (state == ARMED || state == ARM_REQUEST) {

                    Serial.println("Calibrare refuzata: opriti mai intai cu 's'.");

                } else if (raw < 0) {

                    Serial.println("Calibrare refuzata: unghi AS5600 invalid.");

                } else {

                    activeAngleOffset.store(raw);

                    // Scrierea in flash dureaza cativa ms si poate
                    // intarzia un ciclu de control; nu conteaza,
                    // reglarea este oprita.
                    Preferences prefs;
                    bool saved = prefs.begin(NVS_NAMESPACE, false) &&
                                 prefs.putInt(NVS_OFFSET_KEY, raw) > 0;
                    prefs.end();

                    Serial.printf("Calibrare: offset = %d (%s)\n",
                                  raw,
                                  saved ? "salvat" : "EROARE salvare");
                }
            }

            // Stergerea calibrarii salvate: revenire la offsetul
            // din config.h (de exemplu dupa lipirea magnetului).
            if (command == 'r') {

                int state = testState.load();

                if (state == ARMED || state == ARM_REQUEST) {

                    Serial.println("Resetare calibrare refuzata: opriti mai intai cu 's'.");

                } else {

                    activeAngleOffset.store(angleOffset);

                    Preferences prefs;
                    if (prefs.begin(NVS_NAMESPACE, false)) {
                        prefs.remove(NVS_OFFSET_KEY);
                    }
                    prefs.end();

                    Serial.printf("Calibrare stearsa: offset = %d (config.h)\n",
                                  angleOffset);
                }
            }
        }

    }
}

// Apelata de nucleul USB (task-ul de evenimente) la sosirea datelor.
// Doar deblocheaza CommandTask; prelucrarea se face in task.
void onUsbReceive(void *arg,
                  esp_event_base_t eventBase,
                  int32_t eventId,
                  void *eventData) {

    xSemaphoreGive(commandSemaphore);
}
