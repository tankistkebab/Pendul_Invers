#include "as5600.h"
#include <Wire.h>

#include "config.h"

// ============================================================
// 7. FUNCTII PENTRU COMUNICATIA CU SENZORUL AS5600
// ============================================================

// Citeste unul sau mai multi octeti dintr-un registru AS5600.
//
// reg   - adresa registrului care trebuie citit
// count - numarul de octeti care trebuie cititi
//
// Returneaza valoarea citita sau -1 in cazul unei erori I2C.
int readRegister(uint8_t reg, uint8_t count) {

    // Selectarea dispozitivului I2C si a registrului dorit.
    Wire.beginTransmission(AS5600_ADDRESS);
    Wire.write(reg);

    // false permite continuarea comunicatiei prin repeated START,
    // fara generarea unei conditii STOP pe magistrala I2C.
    if (Wire.endTransmission(false) != 0) {
        return -1;
    }

    // Solicitarea numarului necesar de octeti.
    // Verificam daca toti octetii au fost receptionati.
    if (Wire.requestFrom(AS5600_ADDRESS, count) != count) {
        return -1;
    }

    int value = 0;

    // Combinarea octetilor receptionati intr-o singura valoare.
    // Primul octet receptionat este cel mai semnificativ.
    for (int i = 0; i < count; i++) {
        value = (value << 8) | Wire.read();
    }

    return value;
}
