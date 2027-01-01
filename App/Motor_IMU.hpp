// #pragma once

// #include "ICM42688P.h"
// #include "NCS32100.hpp"

// class Motor
// {
// private:

//     AS5600 encoder;

//     void (*setPhaseA)(unsigned int);
//     void (*setPhaseB)(unsigned int);
//     void (*setPhaseC)(unsigned int);

//     // Pins
//     int directionPin;

//     // Motor control parameters
//     const char role;
//     const int polePairCount;
//     float elecAngleOffset; // ***Ensure this is only written to in initElecAngle()
//     float mechAngleOffset; // ***Ensure this is only written to in initMechanicalAngle()
//     const float mechAngleOffset  = 0.0f; // Mechanical angle offset for calibration
//     const float kP;
//     const float kI;
//     const float kD;

//     //Computation
//     float pastTheta = 0.0f;
//     float theta = 0.0f;
//     float currentCumulativeTheta = 0.0f;
//     bool angleInitialized = false;
//     float electricalAngle;
//     static const float pi = 3.14159265358979323846f;
//     static const float twoPi = 2.0f * pi;
//     static const float invSqrt3 = 0.57735027f;
//     static const float sqrt3Over2 = 0.866025403f;
//     const float electModulo;

// public:
//     Motor(const char& Role,
//         const int PolePairCount,
//         void (*APhase)(unsigned int),
//         void (*BPhase)(unsigned int),   
//         void (*CPhase)(unsigned int),
//         int DirectionPin,
//         TwoWire* Bus = &Wire,
//         float Kp,
//         float Ki,
//         float Kd)
//         : role(Role), 
//         polePairCount(PolePairCount),
//         setPhaseA(APhase), 
//         setPhaseB(BPhase), 
//         setPhaseC(CPhase), 
//         directionPin(DirectionPin),
//         encoder(Bus),
//         kP(Kp),
//         kI(Ki),
//         kD(Kd),
//         electModulo(2.0f * pi / static_cast<float>(polePairCount));


//     char getRole() const;

//     void updatePosition();

//     void updateFOC(float desiredVoltage);

//     void PID(float error, float pastError, float dt);

//     void initPosition();
    
//     void initElecAngle();

//     void initMechAngle();

//     float getPostition();
// };


// class IMU {
// private:

// public:
//     IMU(
//         const char& Role,
//         TwoWire* Bus = &Wire)
//         : role(Role);

//     char getRole() const;

//     bool tryStartImuRead();

//     void onSensorDma(SensorDmaStream, DmaEvents);
// };
