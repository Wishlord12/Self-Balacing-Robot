#ifndef ROBOT_STEPPER_H
#define ROBOT_STEPPER_H

#include <Arduino.h>

class RobotStepper {
private:
    uint8_t _stepPin;
    uint8_t _dirPin;
    bool _inverted;
    
    unsigned long _lastToggleTime; // Almacena el último microsegundo de cambio
    unsigned long _halfPeriod;     // Semi-periodo en microsegundos
    bool _stepState;               // Estado actual del pin STEP (HIGH/LOW)
    float _currentSpeedHz;         // Frecuencia actual en Hz (Pasos/segundo)

public:
    // Constructor
    RobotStepper(uint8_t stepPin, uint8_t dirPin, bool inverted = false);
    
    // Inicializa los pines GPIO
    void begin();
    
    // Configura la velocidad en Hz (positiva o negativa)
    void setSpeedHz(float speedHz);
    
    // Genera la conmutación de pulsos (Ejecutada en Core 0)
    void update();
    
    // Detiene el motor de inmediato
    void stop();
};

#endif