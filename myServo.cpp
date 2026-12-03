#include "myServo.h"

MyServo::MyServo(int pin, int initAngle, int minAngle, int maxAngle, int minPulse, int maxPulse, int compensate) {
    _pin = pin;
    _initAngle = initAngle;
    _compensate = compensate;
    _minPulse = minPulse;
    _maxPulse = maxPulse;
    _currentAngle = initAngle;

    if (minAngle == -1 && maxAngle == -1) {
        _minAngle = initAngle - SERVO_ANGLE_DELTA;
        _maxAngle = initAngle + SERVO_ANGLE_DELTA;
    } else {
        _minAngle = minAngle;
        _maxAngle = maxAngle;
    }
}

void MyServo::init() {
    _servo.attach(_pin, _minPulse, _maxPulse);
    setAngle(_initAngle, 0);
}

void MyServo::setAngle(float targetAngle, int delayTime) {
    targetAngle += _compensate;
    targetAngle = constrain(targetAngle, _minAngle, _maxAngle);

    _currentAngle = targetAngle;
    _servo.write(targetAngle);

    if (delayTime > 0) {
        delay(delayTime);
    }
}

float MyServo::getCurrentAngle() {
    return _currentAngle;
}

Servo& MyServo::getServo() {
    return _servo;
}
