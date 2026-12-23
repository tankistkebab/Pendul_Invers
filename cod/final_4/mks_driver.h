// mks_driver.h - protocolul UART cu driverul MKS SERVO42C.
// Toate functiile asteapta raspunsul blocant (Serial0.readBytes,
// timeout UART_TIMEOUT_MS) si se apeleaza numai din MotorTask.
#pragma once

#include <Arduino.h>

// Citeste pozitia cumulata a encoderului motorului.
bool readMotorEncoder(int64_t &position);

// Trimite o comanda si verifica raspunsul de 3 octeti.
bool sendMotorCommand(uint8_t functionCode, bool hasData, uint8_t value);

// Activarea/dezactivarea bobinelor (0xF3).
bool enableMotor(bool enable);

// Rotire cu viteza si sens (0xF6); speed = 1..127.
bool rotateMotor(bool reverse, uint8_t speed);

// Oprire (0xF7).
bool stopMotor();

// Oprire cu actualizarea confirmarii; la esec trece in LOCKED.
void requestMotorStop();
