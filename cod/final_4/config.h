// config.h - toti parametrii aplicatiei (perioade, senzor, filtru,
// regulatoare, limite, revenire, UART, transmisie, actionare, task-uri).
#pragma once

#include <Arduino.h>
#include "freertos/FreeRTOS.h"

// ============================================================
// 1. PERIOADE DE ESANTIONARE SI TASK-URI FREERTOS
// ============================================================

// Regulatorul de unghi se executa la 200 Hz.
constexpr uint32_t Ts_angle_ms = 5;

// Regulatorul de pozitie si MotorTask se executa la 50 Hz.
constexpr uint32_t Ts_position_ms = 20;

// Raportul dintre bucla de unghi si cea de pozitie (4 * 5 ms = 20 ms).
constexpr uint32_t positionLoopDivider = Ts_position_ms / Ts_angle_ms;

// Telemetria se trimite o data la 20 de cicluri de unghi (100 ms, 10 Hz).
constexpr uint32_t telemetryDivider = 20;

// Intervalul de actualizare a high-water mark-ului de stiva (200 * 5 ms = 1 s).
constexpr uint32_t stackCheckControlDivider = 200;
constexpr uint32_t stackCheckMotorDivider = 50;
constexpr uint32_t stackPrintTelemetryDivider = 20; // 2 s

// Configuratia task-urilor (stiva in octeti, prioritati ale aplicatiei, nuclee).
constexpr uint32_t CONTROL_TASK_STACK = 4096;
constexpr UBaseType_t CONTROL_TASK_PRIO = 4;
constexpr BaseType_t CONTROL_TASK_CORE = 1;

constexpr uint32_t MOTOR_TASK_STACK = 4096;
constexpr UBaseType_t MOTOR_TASK_PRIO = 3;
constexpr BaseType_t MOTOR_TASK_CORE = 0;

constexpr uint32_t COMMAND_TASK_STACK = 4096;
constexpr UBaseType_t COMMAND_TASK_PRIO = 2;
constexpr BaseType_t COMMAND_TASK_CORE = 0;

constexpr uint32_t TELEMETRY_TASK_STACK = 4096;
constexpr UBaseType_t TELEMETRY_TASK_PRIO = 1;
constexpr BaseType_t TELEMETRY_TASK_CORE = 0;

// ============================================================
// 2. PARAMETRI SENZOR AS5600
// ============================================================

constexpr uint8_t AS5600_ADDRESS = 0x36;
constexpr uint8_t RAW_ANGLE_REG  = 0x0C;
constexpr uint8_t STATUS_REG     = 0x0B;

// Senzorul are o rezolutie de 12 biti (4096 valori/rotatie).
constexpr int encoderCounts = 4096;

// Valoarea RAW implicita corespunzatoare pozitiei verticale superioare.
// Istoric experimental: 3442 -> 1153 (11 dec 2026) -> 1134 -> 1160 -> 1146 -> 1089
// (magnetul nefixat s-a rotit pe ax; trebuie lipit mecanic).
// La pornire este inlocuita automat daca exista o calibrare salvata in NVS cu 'c'.
// Reglaj fin: angleOffset_nou = angleOffset + Avg[grade] / 0.0879.
constexpr int angleOffset = 1089;

// Rezolutia unghiulara a senzorului [rad/unitate encoder].
constexpr float angleResolution = 2.0f * (float)PI / encoderCounts;

// ============================================================
// 3. PARAMETRI FILTRU VITEZA UNGHIULARA
// ============================================================

constexpr float Ts_angle = Ts_angle_ms * 0.001f;

// Constanta de timp a filtrului trece-jos [s].
constexpr float tau_filter = 0.020f;

// Coeficientul filtrului discret (0.2212, ca in MATLAB).
const float alpha = 1.0f - expf(-Ts_angle / tau_filter);

// ============================================================
// 4. PARAMETRI REGULATOR PD UNGHI SI PID POZITIE
// ============================================================

// PD de unghi (Ki = 0). Valorile initiale din MATLAB erau 38.17138 / 4.72690;
// Kp_angle a fost ajustat experimental pe montaj.
constexpr float Kp_angle = 40.17138f;
constexpr float Kd_angle = 4.72690f;

// Acceleratia liniara maxima a caruciorului [m/s^2].
constexpr float a_max = 8.0f;

// PID de pozitie. Valorile initiale din MATLAB (fara integrator) erau
// Kp_pos = 0.08551, Kd_pos = 0.14751; au fost reduse cu 0.01 pe montaj.
constexpr float Kp_pos = 0.07551f;
constexpr float Kd_pos = 0.13751f;

// Pozitia de referinta a caruciorului [m].
constexpr float xRef = 0.0f;

// Unghiul maxim de referinta generat de regulatorul de pozitie [rad].
constexpr float thetaRef_max = 3.0f * (float)PI / 180.0f;

// Componenta integrala a regulatorului de pozitie.
// Elimina abaterea stationara fata de x = 0 produsa de erori mici de calibrare
// (fara integrator: x = -delta / Kp_pos; 0.5 grade -> ~11.6 cm, 1 grad -> ~23.1 cm).
// Stabilitate bucla exterioara (s^3 + g_eff*Kd*s^2 + g_eff*Kp*s + g_eff*Ki = 0):
// - cu g_eff = g (aprox. theta = thetaRef): Ki < 0.102; poli -0.69, -0.33 +/- 0.42j.
// - cu castigul static real al buclei interne Kp_a/(Kp_a - g) = 1.323 (g_eff = 1.323*g):
//   Ki < 0.135; poli -1.11, -0.34 +/- 0.35j.
constexpr float Ki_pos = 0.02f;

constexpr float Ts_position = Ts_position_ms * 0.001f;

// Contributia maxima a integratorului la thetaRef [rad] (anti-windup).
constexpr float thetaI_max = 2.0f * (float)PI / 180.0f;

// Pragul unghiular sub care esantioanele intra in media ThetaAvg [rad].
constexpr float thetaAvgMaxAngle = 5.0f * (float)PI / 180.0f;

// ============================================================
// 5. LIMITE DE FUNCTIONARE SI DISTANTA DE FRANARE
// ============================================================

// Abaterea unghiulara maxima din limita de acceleratie [rad].
// Peste atan(a_max / g) (~39.2 grade la 8 m/s^2) pendulul nu mai poate fi
// recuperat nici teoretic. Cu marja de 25%: theta_max ~ 29.4 grade.
// Nota: la v_lim = 0.20 m/s, unghiul recuperabil din repaus este limitat si de
// viteza la ~v_lim / sqrt(g * L_eq) (~8.2 grade).
const float theta_max = 0.75f * atanf(a_max / 9.81f);

// Unghiul maxim permis la armare [rad].
constexpr float thetaArm_max = 10.0f * (float)PI / 180.0f;

// Jumatatea cursei utile fata de centru [m].
// Masurat 11 dec 2026: dreapta +272 mm, stanga -282 mm -> 0.260 m (12 mm rezerva).
// Limita efectiva (x_half - x_margin) este +/- 0.240 m.
constexpr float x_half = 0.260f;
constexpr float x_margin = 0.020f;

// Deceleratia presupusa dupa comanda STOP [m/s^2] si latenta de reactie [s].
constexpr float a_brake = 4.0f;
constexpr float t_latency = 0.040f;

// ============================================================
// 6. PARAMETRI REVENIRE AUTOMATA LA x = 0 (HOMING)
// ============================================================

constexpr int homeStep = 2;                     // ~0.0125 m/s
constexpr float homeTolerance = 0.001f;         // [m]
constexpr int64_t homeTimeout_us = 30000000;    // 30 s
constexpr float homeWrongDirection = 0.005f;    // departare maxima admisa fata de minim [m]

// ============================================================
// 7. COMUNICATIE UART CU DRIVERUL MKS SERVO42C
// ============================================================

constexpr uint32_t UART_BAUD = 38400;
constexpr uint8_t DRIVER_ADDRESS = 0xE0;

constexpr uint8_t READ_ENCODER = 0x30;
constexpr uint8_t ENABLE_MOTOR = 0xF3;
constexpr uint8_t RUN_MOTOR    = 0xF6;
constexpr uint8_t STOP_MOTOR   = 0xF7;

constexpr int RESPONSE_LENGTH = 8;
constexpr uint32_t UART_TIMEOUT_MS = 10;

// ============================================================
// 8. ENCODER MOTOR, TRANSMISIE GT2 SI ACTIONARE
// ============================================================

// Encoderul fizic are 14 biti, iar protocolul raporteaza 65536 unitati/rotatie.
constexpr int64_t motorEncoderCounts = 65536;

constexpr float beltPitch = 0.002f;
constexpr int pulleyTeeth = 20;
constexpr float distancePerRev = beltPitch * pulleyTeeth;

constexpr int64_t motorMaxAge_us = 40000;
constexpr int64_t commandMaxAge_us = 20000;

constexpr int motorSteps = 200;
constexpr int microsteps = 16;

// Rezolutia comenzii de viteza [m/s] (0.00625 m/s la 16 micropasi).
constexpr float velocityResolution =
    30000.0f * distancePerRev / (60.0f * microsteps * motorSteps);

// Viteza maxima permisa [m/s]; treapta maxima este derivata automat.
// Etape: 0.025 (4), 0.05 (8), 0.10 (16), 0.20 (32), 0.40 (64, viteza de proiect).
constexpr float testVmax = 0.20f;
constexpr int testMaxStep = (int)(testVmax / velocityResolution + 0.5f);
static_assert(testMaxStep >= 1 && testMaxStep <= 127,
              "testMaxStep trebuie sa fie in intervalul 1..127");
