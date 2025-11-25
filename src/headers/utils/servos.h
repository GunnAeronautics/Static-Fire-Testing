#ifndef SERVOS_H
#define SERVOS_H

#include <Arduino.h>
#include <ESP32Servo.h>
#include "../config/config.h"

void deployChute();
void moveFlaps(int power1, int power2, int power3, int power4);
void servoSetup();
void openFlaps();
void closeFlaps();
void undeployChute();

#endif // SERVOS_H
