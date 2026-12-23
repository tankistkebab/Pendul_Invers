// as5600.h - citirea registrelor senzorului de unghi AS5600 (I2C).
#pragma once

#include <Arduino.h>

// Returneaza valoarea citita sau -1 in cazul unei erori I2C.
int readRegister(uint8_t reg, uint8_t count);
