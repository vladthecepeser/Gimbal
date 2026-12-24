#pragma once

#include "app.h"

namespace gimbal {

enum class Imu { imu1, imu2 };
enum class Axis { pitch, roll, yaw };

struct MotorCommands {
    float voltage[3]; // Normalized command in Axis order.
};

struct DmaEvents {
    bool half;
    bool complete;
    bool error;
};

void initializeSensors();
bool beginMotorAlignment();
bool finishMotorCalibration();

// IRQ hooks must be bounded. Return true once the read request is accepted.
// A busy SPI path is retried after its next DMA event.
bool tryStartImuRead(Imu imu);
void onSensorDma(SensorDmaStream stream, DmaEvents events);

// Foreground, once per 1 kHz release. Snapshot completed sensor data and
// calculate all three commands together. A late iteration uses elapsedPeriods.
MotorCommands calculateMotorCommands(unsigned elapsedPeriods);

// 5 kHz PWM IRQ. Consume a coherent, completed encoder sample here.
// Acquisition runs independently on the data-ready and DMA paths.
bool tryUpdatePosition(Axis axis);
void updateFoc(Axis axis, float command);

} // namespace gimbal
