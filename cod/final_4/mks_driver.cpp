#include "mks_driver.h"
#include "shared.h"

// Returneaza true daca raspunsul driverului este valid.
//
// position - pozitia cumulata exprimata in unitati UART
//            (rotatii complete * 65536 + pozitia in rotatie)
bool readMotorEncoder(int64_t &position) {

    // Eliminarea datelor ramase in buffer-ul UART.
    while (Serial0.available()) {
        Serial0.read();
    }

    // Construirea comenzii de citire a encoderului.
    uint8_t command[3] = {
        DRIVER_ADDRESS,
        READ_ENCODER,
        (uint8_t)(DRIVER_ADDRESS + READ_ENCODER)
    };

    // Transmiterea comenzii catre driver.
    Serial0.write(command, sizeof(command));
    Serial0.flush();

    // Buffer pentru raspunsul driverului.
    uint8_t response[RESPONSE_LENGTH];

    int count = 0;

    // Receptionarea celor 8 octeti.
    // readBytes blocheaza task-ul in driverul UART (ESP-IDF) pana la
    // sosirea octetilor sau pana la UART_TIMEOUT_MS; procesorul este
    // cedat celorlalte task-uri in acest timp (fara busy-wait).
    count = (int)Serial0.readBytes(response, RESPONSE_LENGTH);

    // Verificarea lungimii raspunsului.
    if (count != RESPONSE_LENGTH) {
        return false;
    }

    // Verificarea adresei driverului.
    if (response[0] != DRIVER_ADDRESS) {
        return false;
    }

    // Calculul checksum-ului.
    uint8_t checksum = 0;

    for (int i = 0; i < RESPONSE_LENGTH - 1; i++) {
        checksum += response[i];
    }

    // Verificarea integritatii datelor receptionate.
    if (checksum != response[7]) {
        return false;
    }

    // Decodificarea contorului de rotatii.
    // Driverul transmite octetul cel mai semnificativ primul.
    int32_t carry = (int32_t)(
          ((uint32_t)response[1] << 24)
        | ((uint32_t)response[2] << 16)
        | ((uint32_t)response[3] << 8)
        |  (uint32_t)response[4]
    );

    // Decodificarea pozitiei din rotatia curenta.
    uint16_t value = (uint16_t)(
          ((uint16_t)response[5] << 8)
        |  (uint16_t)response[6]
    );

    // Calculul pozitiei cumulate.
    // Utilizam int64_t pentru a evita depasirea domeniului.
    position = (int64_t)carry * motorEncoderCounts + value;

    return true;
}

// ============================================================
// FUNCTII PENTRU COMANDA MOTORULUI PRIN UART
// ============================================================

// Transmite o comanda si verifica raspunsul driverului.
bool sendMotorCommand(uint8_t functionCode,
                      bool hasData,
                      uint8_t value) {

    // Eliminarea datelor ramase in buffer-ul UART.
    while (Serial0.available()) {
        Serial0.read();
    }

    // Construirea pachetului UART.
    uint8_t command[4];

    int length = 0;

    command[length++] = DRIVER_ADDRESS;
    command[length++] = functionCode;

    if (hasData) {
        command[length++] = value;
    }

    // Calculul checksum-ului.
    uint8_t checksum = 0;

    for (int i = 0; i < length; i++) {
        checksum += command[i];
    }

    command[length++] = checksum;

    // Transmiterea comenzii.
    Serial0.write(command, length);
    Serial0.flush();

    // Receptionarea confirmarii driverului.
    uint8_t response[3];

    int count = 0;

    // Asteptare blocanta a celor 3 octeti, cu timeout.
    count = (int)Serial0.readBytes(response, 3);

    // Verificarea lungimii raspunsului.
    if (count != 3) {
        return false;
    }

    // Verificarea adresei.
    if (response[0] != DRIVER_ADDRESS) {
        return false;
    }

    // Verificarea checksum-ului.
    uint8_t responseChecksum =
        (uint8_t)(response[0] + response[1]);

    if (responseChecksum != response[2]) {
        return false;
    }

    // Status 1 indica executarea cu succes.
    return response[1] == 0x01;
}


// Activarea sau dezactivarea motorului.
bool enableMotor(bool enable) {

    return sendMotorCommand(
        ENABLE_MOTOR,
        true,
        enable ? 0x01 : 0x00
    );
}


// Comandarea vitezei si sensului de rotatie.
bool rotateMotor(bool reverse, uint8_t speed) {

    speed = constrain(speed, 1, 127);

    uint8_t value = speed;

    // Bitul 7 reprezinta sensul de rotatie.
    if (reverse) {
        value |= 0x80;
    }

    return sendMotorCommand(
        RUN_MOTOR,
        true,
        value
    );
}


// Oprirea motorului.
bool stopMotor() {

    return sendMotorCommand(
        STOP_MOTOR,
        false,
        0
    );
}


// Solicitarea opririi si actualizarea starii.
void requestMotorStop() {
    bool stopped = stopMotor();
    stopAcknowledged.store(stopped);

    if (stopped) {
        appliedStep.store(0);
        if (stopLatencyPending.exchange(false)) {
            uint32_t elapsed = (uint32_t)esp_timer_get_time() - stopRequestedAt_us.load();
            lastStopLatency_us.store((int32_t)elapsed);
        }
    } else {
        // Blocarea repornirii in cazul unei erori STOP.
        testState.store(LOCKED);
    }
}
