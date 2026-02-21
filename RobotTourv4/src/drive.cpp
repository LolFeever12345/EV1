#include "Drive.h"
#include <math.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <kalman.h>

void Drive::begin()
{
    Serial.begin(9600);
    Rmotor.begin();
    Lmotor.begin();
    if (!mpu.begin())
    {
        Serial.println("Failed to find MPU6050 chip");
        while (1)
        {
            delay(10);
        }
    }
    Serial.println("MPU6050 Found!");
    // set accelerometer range to +-8G
    mpu.setAccelerometerRange(MPU6050_RANGE_8_G);

    // set gyro range to +- 500 deg/s
    mpu.setGyroRange(MPU6050_RANGE_500_DEG);

    // set filter bandwidth to 21 Hz
    mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);

    sensors_event_t a, g, temp;
    mpu.getEvent(&a, &g, &temp);

    for (int i = 0; i < 1000; i++)
    {
        bias += g.gyro.z;
        delay(1);
    }

    bias = bias / 1000.f;
    Serial.print("Gyro Calibration done");

    delay(100);
}

// EKF Assisted Drive Distance with smooth accel + decel
void Drive::driveDistance(float distance, int speed, float theta)
{
    sensors_event_t a, g, temp;
    reset();
    Lcon.reset();
    Rcon.reset();

    float targetTheta = theta;

    // --- Tuning constants ---
    const float SLOW_DOWN_DIST = 50.f;   // decel window
    const float RAMP_UP_DIST   = 0.f;    // accel window
    const int   MIN_SPEED      = 35;      // stall protection
    const float STOP_EPSILON   = 0.01f;   // ~1 cm

    int direction = (distance >= 0) ? 1 : -1;
    speed = abs(speed);

    unsigned long prevTime = micros();
    unsigned long now = micros();

    float dt = 0.0f;
    float lastLeftDist = 0.0f;
    float lastRightDist = 0.0f;

    float startX = ekf.getX();
    float startY = ekf.getY();
    float traveled = 0.0f;

    while (abs(traveled) < abs(distance))
    {
        now = micros();
        dt = (now - prevTime) / 1000000.f;

        if (dt >= 0.002f)
        {
            // --- Encoders ---
            float leftDist  = Lenc.read() * Lcon.MPC;
            float rightDist = Renc.read() * Rcon.MPC;

            float deltaLeft  = leftDist  - lastLeftDist;
            float deltaRight = rightDist - lastRightDist;

            ekf.predict(deltaLeft, deltaRight);

            lastLeftDist  = leftDist;
            lastRightDist = rightDist;

            // --- Gyro ---
            mpu.getEvent(&a, &g, &temp);
            float gyroZ = g.gyro.z - bias;
            ekf.update(gyroZ, dt);

            // --- Distance traveled ---
            float dx = ekf.getX() - startX;
            float dy = ekf.getY() - startY;
            traveled = sqrt(dx * dx + dy * dy);

            float remaining = abs(distance) - traveled;
            remaining = max(remaining, 0.0f);

            // =============================
            // Smooth accel + decel profile
            // =============================
            float speedScale = 2.0f;

            // Acceleration ramp (quadratic)
            if (traveled < RAMP_UP_DIST)
            {
                float x = traveled / RAMP_UP_DIST;
                speedScale = x * x;
            }

            // Deceleration ramp (quadratic)
            if (remaining < SLOW_DOWN_DIST)
            {
                float x = remaining / SLOW_DOWN_DIST;
                speedScale = min(speedScale, x * x);
            }

            int commandedSpeed = MIN_SPEED +
                (speed - MIN_SPEED) * speedScale;

            commandedSpeed = constrain(commandedSpeed, MIN_SPEED, speed);
            commandedSpeed *= direction;

            // --- Heading correction ---
            float headingError = targetTheta - ekf.getTheta();
            float steeringCorrection = Kc * headingError;

            int RightMotorSpeed = commandedSpeed + steeringCorrection;
            int LeftMotorSpeed  = commandedSpeed - steeringCorrection;

            Lmotor.drive(Lcon.output(Lenc, LeftMotorSpeed, dt));
            Rmotor.drive(Rcon.output(Renc, RightMotorSpeed, dt));

            if (remaining < STOP_EPSILON)
                break;

            prevTime = now;
        }
    }

    stop();
}



void Drive::driveStraightMission(float distance, int speed) {
    // Reset everything because we are starting a NEW run from the start line
    ekf.reset(); 
    reset(); // Reset motor encoders
    
    // 2. Drive at heading 0
    driveDistance(distance, speed, 0.0f);
}

void Drive::trapezoidManuever(float lateralDistance, float totalDistance, int speed)
{
    // Implementation of trapezoidal maneuver
    // This function would control the vehicle to move in a trapezoidal path
    // based on the provided lateral distance and total distance.
    // distance inputs in meters

    float d = totalDistance;
    float h = lateralDistance; // should be 0.5m

    float DiagonalDistance = (sqrt(((d / 4) * (d / 4)) + (h * h))) * 1000.f; // in mm
    float DistanceThroughGate = (d / 2.f) * 1000.f;                          // in mm

    float angle = atan2(h, d / 4); // angle in radians

    ekf.reset();

    enum State
    {
        INIT_TURN,
        DIAGONAL_TRANSIT_1,
        ALIGN_GATE,
        DRIVE_GATE,
        EXIT_TURN,
        DIAGONAL_TRANSIT_2,
        COMPLETE
    };

    State currentState = INIT_TURN;

    while (currentState != COMPLETE)
    {
        switch (currentState)
        {
        case INIT_TURN:
            // Turn towards the first diagonal
            // Assuming a function turn(angle, speed) exists
            turn(angle * 180.0f / PI, speed); // converting to degrees for turn function
            currentState = DIAGONAL_TRANSIT_1;
            break;
        case DIAGONAL_TRANSIT_1:
            // Drive the diagonal distance
            driveDistance(DiagonalDistance, speed, angle);
            currentState = ALIGN_GATE;
            break;
        case ALIGN_GATE:
            // Align to face the gate directly
            turn(-angle * 180.0f / PI, speed); // negative angle to realign
            currentState = DRIVE_GATE;
            break;
        case DRIVE_GATE:
            // Drive through the gate
            driveDistance(DistanceThroughGate, speed, 0.0f);
            currentState = EXIT_TURN;
            break;
        case EXIT_TURN:
            // Turn to face the exit diagonal
            turn(-angle * 180.0f / PI, speed);
            currentState = DIAGONAL_TRANSIT_2;
            break;
        case DIAGONAL_TRANSIT_2:
            // Drive the second diagonal distance
            driveDistance(DiagonalDistance, speed, -angle);
            currentState = COMPLETE;
            break;
        case COMPLETE:
            // Maneuver complete
            stop();
            break;
        }
    }
    stop(); // just in case
}

void Drive::stop()
{
    Rmotor.drive(0);
    Lmotor.drive(0);
}

void Drive::reset()
{
    Renc.write(0);
    Lenc.write(0);
}

uint8_t Drive::startPWM(int linSpeed)
{
    float outputI = 40.f - 40.f * log(1 - abs(linSpeed) / 550.f);
    uint8_t output = constrain((int)outputI, 40, 230);
    return output;
}

void Drive::turnL(int speed)
{
    reset();
    Lcon.reset();
    Rcon.reset();
    unsigned long prevTime = millis();
    float currDistanceLeft = 0.f;
    float currDistanceRight = 0.f;
    unsigned long now = millis();
    unsigned long start = millis();
    float dt = (now - prevTime) / 1000.f;
    while (currDistanceLeft < (250 + wBase / 2.f) * (PI / 2.f) && currDistanceRight < (250 - wBase / 2.f) * (PI / 2.f))
    {
        dt = (now - prevTime) / 1000.f;
        if (dt >= 0.02f)
        {
            Lmotor.drive(Lcon.output(Lenc, speed * 1.54, dt));
            Rmotor.drive(Rcon.output(Renc, speed, dt));
            prevTime = now;
            currDistanceLeft = Lenc.read() * Lcon.MPC;
            currDistanceRight = Renc.read() * Rcon.MPC;
            Serial.print(now - start);
            Serial.print(",");
            Serial.print(Lcon.aSpeed);
            Serial.print(",");
            Serial.print(Rcon.aSpeed);
            Serial.print(",");
            Serial.print(speed * 1.54f);
            Serial.print(",");
            Serial.print(speed);
            Serial.print(",");
            Serial.print(currDistanceLeft);
            Serial.print(",");
            Serial.println(currDistanceRight);
        }
        now = millis();
    }
    stop();
}

void Drive::turnR(int speed)
{
    reset();
    Lcon.reset();
    Rcon.reset();
    unsigned long prevTime = millis();
    float currDistanceLeft = 0.f;
    float currDistanceRight = 0.f;
    unsigned long now = millis();
    unsigned long start = millis();
    float dt = (now - prevTime) / 1000.f;
    while (currDistanceLeft < (250 - wBase / 2.f) * (PI / 2.f) && currDistanceRight < (250 + wBase / 2.f) * (PI / 2.f))
    {
        dt = (now - prevTime) / 1000.f;
        if (dt >= 0.02f)
        {
            Lmotor.drive(Lcon.output(Lenc, speed * 1.54f, dt));
            Rmotor.drive(Rcon.output(Renc, speed, dt));
            prevTime = now;
            currDistanceLeft = Lenc.read() * Lcon.MPC;
            currDistanceRight = Renc.read() * Rcon.MPC;
            Serial.print(now - start);
            Serial.print(",");
            Serial.print(Lcon.aSpeed);
            Serial.print(",");
            Serial.print(Rcon.aSpeed);
            Serial.print(",");
            Serial.print(speed);
            Serial.print(",");
            Serial.print(speed * 1.54f);
            Serial.print(",");
            Serial.print(currDistanceLeft);
            Serial.print(",");
            Serial.println(currDistanceRight);
        }
        now = millis();
    }
    stop();
}

void Drive::sTurnL(int speed)
{
    sensors_event_t a, g, temp;
    mpu.getEvent(&a, &g, &temp);
    float heading = 0.f;
    reset();
    Lcon.reset();
    Rcon.reset();
    unsigned long prevTime = millis();
    unsigned long now = millis();
    unsigned long start = millis();
    float dt = (now - prevTime) / 1000.f;

    while (abs(heading) + 4 * PI / 180.f < PI / 2)
    {
        mpu.getEvent(&a, &g, &temp);
        dt = (now - prevTime) / 1000.f;
        if (abs(heading) > (PI / 2.f) * 0.8)
        {
            speed = constrain(speed / 2, 50, speed);
        }
        if (dt >= 0.002f)
        {
            Lmotor.drive(Lcon.output(Lenc, speed * -1, dt));
            Rmotor.drive(Rcon.output(Renc, speed, dt));
            prevTime = now;
        }
        now = millis();
        heading += (g.gyro.z - bias) * dt;
    }
    stop();
}

void Drive::sTurnR(int speed)
{
    sensors_event_t a, g, temp;
    mpu.getEvent(&a, &g, &temp);
    float heading = 0.f;
    reset();
    Lcon.reset();
    Rcon.reset();
    unsigned long prevTime = millis();
    unsigned long now = millis();
    unsigned long start = millis();
    float dt = (now - prevTime) / 1000.f;

    while (abs(heading) + 4 * PI / 180.f < PI / 2)
    {
        mpu.getEvent(&a, &g, &temp);
        dt = (now - prevTime) / 1000.f;
        if (abs(heading) > (PI / 2.f) * 0.8)
        {
            speed = constrain(speed / 2, 50, speed);
        }
        if (dt >= 0.002f)
        {
            Lmotor.drive(Lcon.output(Lenc, speed, dt));
            Rmotor.drive(Rcon.output(Renc, speed * -1, dt));
            prevTime = now;
        }
        now = millis();
        heading += (g.gyro.z - bias) * dt;
    }
    stop();
}

void Drive::turn(float degree, int speed)
{
    sensors_event_t a, g, temp;
    mpu.getEvent(&a, &g, &temp);
    float heading = 0.f;
    reset();
    Lcon.reset();
    Rcon.reset();
    unsigned long prevTime = millis();
    unsigned long now = millis();
    unsigned long start = millis();
    float dt = (now - prevTime) / 1000.f;
    if (degree < 0)
    {
        speed = -1 * speed;
    }

    while (abs(heading) + 4 / 90 * degree * PI / 180.f < degree * PI / 180.f)
    {
        mpu.getEvent(&a, &g, &temp);
        now = millis();
        dt = (now - prevTime) / 1000.f;
        if (abs(heading) > degree * (PI / 180.f) * 0.8)
        {
            speed = constrain(speed / 2, 50, speed);
        }
        if (dt >= 0.02f)
        {
            Lmotor.drive(Lcon.output(Lenc, speed, dt));
            Rmotor.drive(Rcon.output(Renc, speed * -1, dt));
            prevTime = now;
            Serial.print(now - start);
            Serial.print(",");
            Serial.print(Lcon.aSpeed);
            Serial.print(",");
            Serial.print(Rcon.aSpeed);
            Serial.print(",");
            Serial.print(speed);
            Serial.print(",");
            Serial.print(speed * -1);
            Serial.print(",");
            Serial.println(heading);
        }
        heading += (g.gyro.z - bias) * dt;
    }
    stop();
}

void Drive::accel(int targetSpeed, int accelRate)
{
    int tspeed = 0;
    unsigned long start = millis();
    unsigned long prevTime = millis();
    unsigned long now = millis();
    float dt = (now - prevTime) / 1000.f;
    float adt = (now - prevTime) / 1000.f;
    int conAccel = accelRate;
    sensors_event_t a, g, temp;
    mpu.getEvent(&a, &g, &temp);
    while (Lcon.aSpeed < targetSpeed && Rcon.aSpeed < targetSpeed)
    {
        now = millis();
        dt = (now - prevTime) / 1000.f;
        if (dt >= 0.02f)
        {
            if (adt >= 0.6f)
            {
                conAccel = accelRate;
                adt = 0.f;
            }
            else
            {
                conAccel = 0;
            }
            Lmotor.drive(Lcon.output(Lenc, tspeed, dt));
            Rmotor.drive(Rcon.output(Renc, tspeed, dt));
            prevTime = now;
            tspeed += accelRate * dt;
            Serial.print((now - start) / 1000.f);
            Serial.print(",");
            Serial.print(Lcon.aSpeed);
            Serial.print(",");
            Serial.print(Rcon.aSpeed);
            Serial.print(",");
            Serial.println(tspeed);
        }
    }
}