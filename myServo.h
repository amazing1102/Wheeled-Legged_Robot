#ifndef MY_SERVO_H
#define MY_SERVO_H

#include <ESP32Servo.h>

#define SERVO_ANGLE_DELTA 30

class MyServo {
public:
    MyServo(int pin, int initAngle = 0, int minAngle = -1, int maxAngle = -1,
            int minPulse = 500, int maxPulse = 2500, int compensate = 0);
    void init();
    void setAngle(float targetAngle, int delayTime = 0);
    float getCurrentAngle();
    Servo& getServo();

private:
    Servo _servo;
    int _pin;
    int _initAngle;
    int _compensate;
    int _minPulse;
    int _maxPulse;
    float _currentAngle;
    int _minAngle;
    int _maxAngle;
};

#endif
