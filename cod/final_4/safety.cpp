#include "safety.h"
#include "shared.h"

// Verificarea incadrarii caruciorului in limitele de cursa,
// tinand cont de distanta necesara opririi.
//
// d_stop = v^2 / (2 * a_brake) + |v| * t_latency
//
// Daca, la viteza curenta, caruciorul nu se mai poate opri inainte
// de limita, pozitia este considerata nesigura.
bool isPositionSafe(float x, float v) {

    if (!isfinite(x) || !isfinite(v)) {
        return false;
    }

    const float limit = x_half - x_margin;

    if (fabsf(x) >= limit) {
        return false;
    }

    const float d_stop =
        v * v / (2.0f * a_brake) + fabsf(v) * t_latency;

    if (v > 0.0f && x + d_stop >= limit) {
        return false;
    }

    if (v < 0.0f && x - d_stop <= -limit) {
        return false;
    }

    return true;
}

// Conversia starii de test intr-un text pentru afisare.
const char *getTestStateName(int state) {

    switch (state) {

        case WAIT_ARM:
            return "WAIT_ARM";

        case ARM_REQUEST:
            return "ARM_REQUEST";

        case ARMED:
            return "ARMED";

        case LOCKED:
            return "LOCKED";

        case HOME_REQUEST:
            return "HOME_REQUEST";

        case HOMING:
            return "HOMING";

        default:
            return "UNKNOWN";
    }
}
