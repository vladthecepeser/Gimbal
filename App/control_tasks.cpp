#include "control_tasks.hpp"

namespace gimbal {

void initializeSensors()
{
    // Configure the sensors, arm the encoder RX DMA channels and enable IMU DRDY.
}

bool beginMotorAlignment()
{
    // Apply the alignment vector when the motor drivers are ready.
    // The PWM counters already share a running time base.
    return false;
}

bool finishMotorCalibration()
{
    // Capture the electrical offsets, stabilization reference and mechanical zeros.
    return false;
}

bool tryStartImuRead(Imu)
{
    // Start this IMU's nonblocking SPI transfer when its bus is available.
    return false;
}

void onSensorDma(SensorDmaStream, DmaEvents)
{
    // Handle errors, finish the transaction, then publish complete samples.
    // A TX DMA completion alone does not establish that SPI is idle.
}

MotorCommands calculateMotorCommands(unsigned)
{
    // Use the latest valid sensor estimates to update the three axis commands.
    return {};
}

bool tryUpdatePosition(Axis)
{
    // Update the electrical angle from the latest valid encoder sample.
    return false;
}

void updateFoc(Axis, float)
{
    // Write this axis's preloaded phase compare registers before the next update.
}

} // namespace gimbal
