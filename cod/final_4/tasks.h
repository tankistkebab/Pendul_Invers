// tasks.h - functiile task-urilor FreeRTOS ale aplicatiei.
#pragma once

#include <Arduino.h>
#include "esp_event.h"

// Nucleul 1, prioritatea 4, perioada 5 ms (control_task.cpp).
void ControlTask(void *parameter);

// Nucleul 0, prioritatea 3, perioada 20 ms (motor_task.cpp).
void MotorTask(void *parameter);

// Nucleul 0, prioritatea 1, la sosirea datelor (telemetry_task.cpp).
void TelemetryTask(void *parameter);

// Nucleul 0, prioritatea 2, la sosirea tastelor (command_task.cpp).
void CommandTask(void *parameter);

// Apelata la evenimentul de receptie USB; deblocheaza CommandTask.
void onUsbReceive(void *arg, esp_event_base_t eventBase,
                  int32_t eventId, void *eventData);
