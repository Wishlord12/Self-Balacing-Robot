#include "RobotStepper.h"

RobotStepper::RobotStepper(uint8_t stepPin, uint8_t dirPin, bool inverted) {
    _stepPin = stepPin;
    _dirPin = dirPin;
    _inverted = inverted;
    _lastToggleTime = 0;
    _halfPeriod = 0;
    _stepState = false;
    _currentSpeedHz = 0;
}

void RobotStepper::begin() {
    pinMode(_stepPin, OUTPUT);
    pinMode(_dirPin, OUTPUT);
    digitalWrite(_stepPin, LOW);
    digitalWrite(_dirPin, LOW);
}

void RobotStepper::setSpeedHz(float speedHz) {
    _currentSpeedHz = speedHz;
    
    // 1. Determinar el sentido de giro
    if (speedHz > 0) {
        digitalWrite(_dirPin, _inverted ? LOW : HIGH);
    } else if (speedHz < 0) {
        digitalWrite(_dirPin, _inverted ? HIGH : LOW);
    }
    
    // 2. Calcular el semi-periodo del pulso
    float absSpeed = abs(speedHz);
    
    if (absSpeed < 1.0) {
        _halfPeriod = 0; // Velocidad nula o despreciable
    } else {
        // T_us = 1,000,000 / Frecuencia -> Semi-periodo = T / 2 = 500,000 / Frecuencia
        _halfPeriod = (unsigned long)(500000.0 / absSpeed);
    }
}

// IRAM_ATTR opcional: permite ejecución directa en memoria RAM interna
void IRAM_ATTR RobotStepper::update() {
    if (_halfPeriod == 0) return;
    
    unsigned long currentTime = micros();
    
    if (currentTime - _lastToggleTime >= _halfPeriod) {
        _lastToggleTime = currentTime;
        _stepState = !_stepState;
        digitalWrite(_stepPin, _stepState);
    }
}

void RobotStepper::stop() {
    _halfPeriod = 0;
    _currentSpeedHz = 0;
    digitalWrite(_stepPin, LOW);
}