#include <Wire.h>
#define AS5600_ADDRESS 0x36
#define RAW_ANGLE_REG  0x0C
#define STATUS_REG     0x0B

int readRegister(uint8_t reg, uint8_t count) {
    Wire.beginTransmission(AS5600_ADDRESS);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) return -1;
    if (Wire.requestFrom(AS5600_ADDRESS, count) != count) return -1;
    int value = 0;
    for (int i = 0; i < count; i++) {
        value = (value << 8) | Wire.read();
    }
    return value;
}

void setup() {
    Serial.begin(115200);
    Wire.begin();
    Wire.setClock(100000);
    delay(1000);
    Serial.println("Test senzor AS5600");
    Wire.beginTransmission(AS5600_ADDRESS);
    if (Wire.endTransmission() == 0) {
        Serial.println("AS5600 detectat!");
    } else {
        Serial.println("EROARE: AS5600 nu raspunde!");
    }
}

void loop() {
    int raw = readRegister(RAW_ANGLE_REG, 2);
    int status = readRegister(STATUS_REG, 1);
    if (raw < 0 || status < 0) {
        Serial.println("Eroare comunicatie I2C");
        delay(500);
        return;
    }
    raw = raw & 0x0FFF;
    float angle = raw * 360.0 / 4096.0;
    // Semnare initiala, inainte de calibrarea offsetului.
    float signedAngle = angle;
    if (signedAngle >= 180.0) signedAngle -= 360.0;
    bool magnetDetected = status & 0x20;
    bool magnetTooWeak = status & 0x10;
    bool magnetTooStrong = status & 0x08;
    Serial.print("RAW: "); Serial.print(raw);
    Serial.print(" | Unghi: "); Serial.print(angle, 2);
    Serial.print(" | Unghi semnat: "); Serial.print(signedAngle, 2);
    Serial.print(" | Magnet: ");
    if (!magnetDetected) Serial.println("NEDETECTAT");
    else if (magnetTooWeak) Serial.println("PREA SLAB");
    else if (magnetTooStrong) Serial.println("PREA PUTERNIC");
    else Serial.println("OK");
    // Linii adaugate pentru diagnosticul ulterior al magnetului.
    int agc = readRegister(0x1A, 1);
    int magnitude = readRegister(0x1B, 2);
    if (agc >= 0 && magnitude >= 0) {
        magnitude &= 0x0FFF;
        Serial.print("AGC: "); Serial.print(agc);
        Serial.print(" | Magnitude: "); Serial.println(magnitude);
    } else {
        Serial.println("Eroare citire AGC / Magnitude");
    }
    delay(100);
}
