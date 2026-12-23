// config.h - toti parametrii aplicatiei (perioade, senzor, filtru,
// regulatoare, limite, revenire, UART, transmisie, actionare).
#pragma once

#include <Arduino.h>

// ============================================================
// 1. PERIOADE DE ESANTIONARE
// ============================================================

// Regulatorul de unghi se executa la 200 Hz.
constexpr uint32_t Ts_angle_ms = 5;

// Regulatorul de pozitie se executa la 50 Hz.
constexpr uint32_t Ts_position_ms = 20;


// ============================================================
// 2. PARAMETRI SENZOR AS5600
// ============================================================

// Adresa I2C si registrele utilizate pentru citirea senzorului.
constexpr uint8_t AS5600_ADDRESS = 0x36;
constexpr uint8_t RAW_ANGLE_REG  = 0x0C;
constexpr uint8_t STATUS_REG     = 0x0B;

// Senzorul are o rezolutie de 12 biti (4096 valori/rotatie).
constexpr int encoderCounts = 4096;

// Valoarea RAW corespunzatoare pozitiei verticale superioare.
// Determinata experimental: RAW cu pendulul in jos minus 2048.
// 11 dec 2026, dupa refacerea cablajului: RAW jos = 3201 -> 1153
// (valoarea anterioara era 3442). Dupa testele de echilibrare magnetul
// s-a rotit pe ax (pendul jos = 178.33 grade): RAW jos = 3182 -> 1134.
// ATENTIE: magnetul trebuie lipit, altfel offsetul se schimba din nou.
// Verificare cu nivela telefonului: la verticala reala senzorul arata
// +1..+3 grade fata de calibrarea din pozitia de jos (magnetul nu este
// perfect centrat, deci sus nu este exact la 180 de grade de jos).
// Se corecteaza cu +26 unitati (~2.3 grade): 1134 -> 1160.
// Cu 1160 caruciorul pleaca mult spre dreapta dupa armare: senzorul
// citeste prea putin la verticala reala (theta < 0), deci offsetul
// este prea mare. Corectie -14 unitati (~1.2 grade): 1160 -> 1146.
// Reglaj fin: ThetaAvg (media unghiului masurat pe durata echilibrarii)
// este chiar eroarea de calibrare:
//   angleOffset_nou = angleOffset + ThetaAvg[grade] / 0.0879
constexpr int angleOffset = 1089;

// Rezolutia unghiulara a senzorului [rad/unitate encoder].
constexpr float angleResolution = 2.0f * PI / encoderCounts;


// ============================================================
// 3. PARAMETRI FILTRU VITEZA UNGHIULARA
// ============================================================

// Perioada de esantionare a regulatorului de unghi [s].
constexpr float Ts_angle = 0.005f;

// Constanta de timp a filtrului trece-jos [s].
constexpr float tau_filter = 0.020f;

// Coeficientul filtrului discret (0.2212, ca in MATLAB).
const float alpha = 1.0f - expf(-Ts_angle / tau_filter);


// ============================================================
// 4. PARAMETRI REGULATOR PD UNGHI
// ============================================================

// Coeficientii regulatorului (proiectati in MATLAB; Kp_angle
// ajustat experimental pe montaj de la 38.17 la 40.17).
// Componenta integrala este nula (Ki = 0).
constexpr float Kp_angle = 40.17138f;
constexpr float Kd_angle = 4.72690f;

// Acceleratia liniara maxima a caruciorului [m/s^2].
constexpr float a_max = 8.0f;

// ============================================================
// PARAMETRI REGULATOR PID POZITIE
// ============================================================

// Coeficientii P si D ajustati experimental pe montaj
// (redusi cu 0.01 fata de valorile initiale din MATLAB).
constexpr float Kp_pos = 0.07551f;
constexpr float Kd_pos = 0.13751f;

// Pozitia de referinta a caruciorului [m].
constexpr float xRef = 0.0f;

// Unghiul maxim de referinta generat de regulatorul
// de pozitie [rad].
constexpr float thetaRef_max = 3.0f * PI / 180.0f;

// Componenta integrala a regulatorului de pozitie.
// Elimina abaterea stationara a caruciorului fata de x = 0, produsa de
// erori mici de calibrare a unghiului (x = eroare / Kp_pos: 0.5 grade
// -> ~11.6 cm) si de frecari.
// Stabilitate (bucla exterioara, a = g_eff * thetaRef, cu
// g_eff = g * Kp_angle / (Kp_angle - g) ~= 12.98 m/s^2):
//   s^3 + g_eff*Kd_pos*s^2 + g_eff*Kp_pos*s + g_eff*Ki_pos = 0
//   stabil pentru Ki_pos < Kp_pos * Kd_pos * g_eff ~= 0.135
//   (sau < 0.102 in aproximatia simplificata g_eff ~= g = 9.81).
//   Cu Kp_pos = 0.07551, Kd_pos = 0.13751 si Ki_pos = 0.02, polii sunt
//   -1.11 si -0.34 +/- 0.35j (amortizare ~0.70, fara oscilatii mari);
//   abaterea stationara se elimina in cateva secunde.
constexpr float Ki_pos = 0.02f;

// Perioada regulatorului de pozitie [s].
constexpr float Ts_position = 0.020f;

// Contributia maxima a integratorului la thetaRef [rad] (anti-windup).
constexpr float thetaI_max = 2.0f * PI / 180.0f;

// ============================================================
// 5. LIMITE DE FUNCTIONARE
// ============================================================

// Abaterea unghiulara maxima fata de verticala superioara [rad].
//
// Pentru a opri caderea, caruciorul trebuie sa accelereze cu
// cel putin g * tan(theta). Peste atan(a_max / g) pendulul nu mai
// poate fi recuperat nici teoretic (~39 grade pentru a_max = 8).
// Se pastreaza o marja de 25%: theta_max ~ 29 grade.
const float theta_max = 0.75f * atanf(a_max / 9.81f);

// ============================================================
// LIMITE DE CURSA CU DISTANTA DE FRANARE
// ============================================================

// Jumatatea cursei utile a caruciorului fata de centru [m].
// Masurat 11 dec 2026: capat dreapta +272 mm, capat stanga -282 mm.
// Se ia partea mai scurta, cu 12 mm rezerva: 0.26 m.
// Limita efectiva (x_half - x_margin) este +/- 240 mm.
constexpr float x_half = 0.260f;

// Marja fixa fata de capatul cursei [m].
constexpr float x_margin = 0.020f;

// Deceleratia presupusa dupa comanda STOP [m/s^2].
constexpr float a_brake = 4.0f;

// Latenta comenzii: perioada MotorTask + comunicatia UART [s].
constexpr float t_latency = 0.040f;

// ============================================================
// PARAMETRI REVENIRE AUTOMATA LA x = 0 (HOMING)
// ============================================================

// Treapta de viteza folosita la revenire (~0.0125 m/s).
constexpr int homeStep = 2;

// Toleranta de oprire in jurul originii [m].
constexpr float homeTolerance = 0.001f;

// Durata maxima a revenirii [us].
constexpr int64_t homeTimeout_us = 30000000;

// Departarea maxima permisa fata de pozitia de start [m].
// Daca |x| creste, sensul este gresit si revenirea se opreste.
constexpr float homeWrongDirection = 0.005f;

// ============================================================
// PARAMETRI COMUNICATIE UART CU DRIVERUL MKS SERVO42C
// ============================================================

// Configuratia UART verificata experimental.
constexpr uint32_t UART_BAUD = 38400;
constexpr uint8_t DRIVER_ADDRESS = 0xE0;

// Comanda pentru citirea encoderului motorului.
constexpr uint8_t READ_ENCODER = 0x30;

// Comenzi UART pentru actionarea motorului.
constexpr uint8_t ENABLE_MOTOR = 0xF3;
constexpr uint8_t RUN_MOTOR    = 0xF6;
constexpr uint8_t STOP_MOTOR   = 0xF7;

// Numarul de octeti receptionati de la driver.
constexpr int RESPONSE_LENGTH = 8;

// Timpul maxim de asteptare a raspunsului UART [ms].
constexpr uint32_t UART_TIMEOUT_MS = 10;


// ============================================================
// PARAMETRI ENCODER MOTOR SI TRANSMISIE GT2
// ============================================================

// Numarul de unitati UART corespunzatoare unei rotatii.
// Encoderul fizic are 14 biti, dar protocolul utilizeaza
// 65536 de unitati pentru reprezentarea unei rotatii.
constexpr int64_t motorEncoderCounts = 65536;

// Parametrii transmisiei mecanice.
constexpr float beltPitch = 0.002f;
constexpr int pulleyTeeth = 20;

// Deplasarea liniara la o rotatie completa [m].
constexpr float distancePerRev = beltPitch * pulleyTeeth;

// Varsta maxima acceptata pentru o masuratoare de pozitie [us].
constexpr int64_t motorMaxAge_us = 40000;
// Varsta maxima acceptata pentru o comanda de viteza [us].
constexpr int64_t commandMaxAge_us = 20000;

// ============================================================
// PARAMETRI ACTIONARE MOTOR
// ============================================================

// Numarul de pasi ai motorului pentru o rotatie completa.
constexpr int motorSteps = 200;

// Numarul de micropasi configurat in driver.
constexpr int microsteps = 16;

// Rezolutia comenzii de viteza [m/s].
constexpr float velocityResolution =
    30000.0f * distancePerRev /
    (60.0f * microsteps * motorSteps);

// Viteza maxima permisa [m/s] si treapta corespunzatoare.
// Se cresc impreuna, in etape: testMaxStep = testVmax / 0.00625.
//   0.025 / 4   teste de logica (validate 11 dec 2026)
//   0.05  / 8   etapa 1 (miscare corecta, fara echilibrare)
//   0.10  / 16  etapa 2
//   0.20  / 32  etapa 3
//   0.40  / 64  viteza de proiect
constexpr float testVmax = 0.20f;
constexpr int testMaxStep = 32;

// Unghiul maxim permis la armarea testului.
constexpr float thetaArm_max = 10.0f * PI / 180.0f;

