// safety.h - functii ajutatoare pentru protectii si afisare.
#pragma once

#include <Arduino.h>

// Verifica daca, la viteza curenta, caruciorul se mai poate opri
// inainte de limita de cursa.
bool isPositionSafe(float x, float v);

// Numele starii aplicatiei, pentru afisare.
const char *getTestStateName(int state);
