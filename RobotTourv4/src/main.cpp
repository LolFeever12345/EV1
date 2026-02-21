#include <Arduino.h>
#include "Motor.h"
#include "PID.h"
#include "Drive.h"
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>

Adafruit_MPU6050 mpu;
Encoder Rencoder(3 /*Encoder Pin A*/, 5 /*Encoder Pin B*/);

Motor Rmotor(8 /*IN1*/, 9 /*IN2*/, 11 /*ENA*/);
Encoder Lencoder(2 /*Encoder Pin A*/, 4 /*Encoder Pin B*/);
Motor Lmotor(6 /*IN3*/ , 7 /*IN4*/ ,10 /*ENB*/);
PID right(.01f/*Kp*/, 0.2f/*Ki*/, 0.0f/*Kd*/, 70.f/*Diameter of the wheels*/, 100.f /*Gear Ratio of Motor*/, 12 /*CPR*/);
PID left(.01f/*Kp*/, 0.232f/*Ki*/, 0.0f/*Kd*/, 70.f/*Diameter of the wheels*/, 100.f /*Gear Ratio of Motor*/, 12 /*CPR*/);
uint8_t butxtonState;

Drive drive(left, right, Lmotor, Rmotor, Lencoder, Rencoder, mpu, 106 /* The distance between the wheels*/, 40 /* The diameter of the wheels*/);

bool lastState = HIGH;

void setup() {
  pinMode(12, INPUT_PULLUP);
  drive.begin();
  Serial.begin(9600);
}


void loop() {
  bool currentState = digitalRead(12);
  bool runState = false;
  if (lastState == HIGH && currentState == LOW) {
    Serial.println("Button pressed");
    runState = !runState;
  }
 
  lastState = currentState;
  delay(20);
  if(runState){
    drive.driveDistance(2000,300,0.f);
    drive.sTurnR(125);
    drive.stop();
    runState = false;
  }

}
