#include "tasks.h"
#include "shared.h"
#include <Preferences.h>
#include <cctype>

// Task responsabil pentru comenzile primite din Serial Monitor (nucleul 0, prio 2).
// Deblocat de evenimentul USB RX prin commandSemaphore (fara interogare periodica).
void CommandTask(void *parameter) {
    (void)parameter;

    Serial.printf("CommandTask ruleaza pe core: %d\n", xPortGetCoreID());
    stackFreeCommand.store((uint32_t)uxTaskGetStackHighWaterMark(nullptr));

    for (;;) {
        xSemaphoreTake(commandSemaphore, portMAX_DELAY);

        while (Serial.available()) {
            char command = (char)std::tolower((unsigned char)Serial.read());

            if (command == 'a') {
                int expected = WAIT_ARM;
                testState.compare_exchange_strong(expected, ARM_REQUEST);

            } else if (command == 's') {
                stopRequestedAt_us.store((uint32_t)esp_timer_get_time());
                stopLatencyPending.store(true);
                testState.store(LOCKED);

            } else if (command == 'h') {
                int expected = LOCKED;
                testState.compare_exchange_strong(expected, HOME_REQUEST);

            } else if (command == 'z') {
                zeroRequest.store(true);

            } else if (command == 'c') {
                // Calibrarea scrie in flash (NVS), care blocheaza cache-ul ambelor
                // nuclee cateva ms; este permisa doar cu motorul oprit (nu in HOMING).
                int state = testState.load();
                int raw = latestRawAngle.load();

                if (state != WAIT_ARM && state != LOCKED) {
                    Serial.println("Calibrare refuzata: opriti mai intai cu 's'.");
                } else if (raw < 0) {
                    Serial.println("Calibrare refuzata: unghi AS5600 invalid.");
                } else {
                    activeAngleOffset.store(raw);

                    Preferences prefs;
                    bool saved = false;
                    if (prefs.begin(NVS_NAMESPACE, false)) {
                        saved = prefs.putInt(NVS_OFFSET_KEY, raw) > 0;
                        prefs.end();
                    }

                    Serial.printf("Calibrare: offset = %d (%s)\n",
                                  raw, saved ? "salvat" : "EROARE salvare");
                }

            } else if (command == 'r') {
                int state = testState.load();

                if (state != WAIT_ARM && state != LOCKED) {
                    Serial.println("Resetare calibrare refuzata: opriti mai intai cu 's'.");
                } else {
                    activeAngleOffset.store(angleOffset);

                    Preferences prefs;
                    if (prefs.begin(NVS_NAMESPACE, false)) {
                        prefs.remove(NVS_OFFSET_KEY);
                        prefs.end();
                    }

                    Serial.printf("Calibrare stearsa: offset = %d (config.h)\n",
                                  angleOffset);
                }
            }
        }

        stackFreeCommand.store((uint32_t)uxTaskGetStackHighWaterMark(nullptr));
    }
}

// Apelata de task-ul de evenimente USB la sosirea datelor.
void onUsbReceive(void *arg,
                  esp_event_base_t eventBase,
                  int32_t eventId,
                  void *eventData) {
    (void)arg;
    (void)eventBase;
    (void)eventId;
    (void)eventData;

    xSemaphoreGive(commandSemaphore);
}
