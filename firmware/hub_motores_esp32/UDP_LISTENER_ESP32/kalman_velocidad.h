#pragma once
// ===================================================================
// kalman_velocidad.h  —  Filtro de Kalman escalar de la velocidad (RPM)
// ===================================================================
// Un filtro independiente por encoder. Modelo de velocidad constante:
//   prediccion  P- = P + Q (dt/Ts_nominal)        x- = x
//   ganancia    K  = P- / (P- + R)
//   correccion  x  = x + K (medida - x),   P = (1 - K) P-
// Reduce la cuantizacion del encoder (1 cuenta en 20 ms = 21.4 RPM con
// 140 CPR) sin cambiar el periodo Ts = 20 ms con que se disenaron los RST.
//
// Usa DEFAULT_RPM_INTERVAL del .ino y constrain() de Arduino.
// Separado del .ino el 28/11/2026 sin cambiar la logica.
// ===================================================================

// Kalman escalar para la velocidad de cada rueda. El estado estimado es RPM;
// se usa un filtro independiente por encoder, tal como requiere el lazo doble.
// Q y R son preliminares y se reajustaran con datos del motor identificado.
struct SpeedKalman {
    float estimate;
    float covariance;
    bool  initialized;
};

const float SPEED_KALMAN_Q = 49.0f;   // varianza de cambio del estado (RPM^2)
const float SPEED_KALMAN_R = 144.0f;  // varianza de medicion (RPM^2)

void resetSpeedKalman(SpeedKalman* filter, float value) {
    filter->estimate = value;
    filter->covariance = SPEED_KALMAN_R;
    filter->initialized = false;
}

float updateSpeedKalman(SpeedKalman* filter, float measurement, float dt) {
    if (!filter->initialized) {
        filter->estimate = measurement;
        filter->covariance = SPEED_KALMAN_R;
        filter->initialized = true;
        return filter->estimate;
    }

    // Modelo de velocidad constante: x[k|k-1] = x[k-1]. La incertidumbre
    // de proceso crece proporcionalmente al tiempo real entre mediciones.
    const float nominalDt = DEFAULT_RPM_INTERVAL * 0.001f;
    const float timeScale = constrain(dt / nominalDt, 0.25f, 4.0f);
    const float predictedCovariance =
        filter->covariance + SPEED_KALMAN_Q * timeScale;
    const float kalmanGain = predictedCovariance /
        (predictedCovariance + SPEED_KALMAN_R);

    filter->estimate += kalmanGain * (measurement - filter->estimate);
    filter->covariance = (1.0f - kalmanGain) * predictedCovariance;
    return filter->estimate;
}
