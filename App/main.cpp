// #include "app.h"
// #include "main.h"

// #include <atomic>


// // Pins: setup in CubeMX. See .ioc for details.

// //Motor specifics
// const int polePairCount = 7;

// const float kpPitch = 0.5f;
// const float kiPitch = 0.1f;
// const float kdPitch = 0.05f;

// const float kpRoll = 0.5f;
// const float kiRoll = 0.1f;
// const float kdRoll = 0.05f;

// const float kpYaw = 0.5f;
// const float kiYaw = 0.1f;
// const float kdYaw = 0.05f;

// //Offsets
// int baseXGyroOffset = 0;
// int baseYGyroOffset = 0;
// int baseZGyroOffset = 0;
// int baseXAccelOffset = 0;
// int baseYAccelOffset = 0;
// int baseZAccelOffset = 0;

// int cameraXGyroOffset = 0;
// int cameraYGyroOffset = 0;
// int cameraZGyroOffset = 0;
// int cameraXAccelOffset = 0;
// int cameraYAccelOffset = 0;
// int cameraZAccelOffset = 0;


// namespace {

// constexpr Axis axes[] = {Axis::pitch, Axis::roll, Axis::yaw};

// Motor Motors[3] = {{'p', 7, Pitch_CH1_SetDutyCycle, Pitch_CH2_SetDutyCycle, Pitch_CH3_SetDutyCycle, pitchDirectionPin, &i2cPitch, kpPitch, kiPitch, kdPitch}, //pitch motor
//                       {'r', 7, Roll_CH1_SetDutyCycle, Roll_CH2_SetDutyCycle, Roll_CH3_SetDutyCycle, rollDirectionPin, &i2cRoll, kpRoll, kiRoll, kdRoll}, //roll
//                       {'y', 7, Yaw_CH1_SetDutyCycle, Yaw_CH2_SetDutyCycle, Yaw_CH3_SetDutyCycle, yawDirectionPin, &i2cYaw, kpYaw, kiYaw, kdYaw}}; //yaw
    
// constexpr uint32_t alignmentMilliseconds = 500;
// volatile uint32_t mainTicks = 0;
// uint32_t servicedTick = 0;
// uint32_t alignmentStart = 0;
// bool aligning = false;
// std::atomic<bool> calibrated{false};

// // Foreground writes the inactive slot and publishes all axes together.
// // The single-core FOC ISR runs to completion before foreground can reuse it.
// gimbal::MotorCommands commands[2]{};
// std::atomic<unsigned> activeSlot{0};

// void startPwmClock()
// {
//     // RM0440 tables 267 and 291. TIM2 UG starts all three PWM counters on
//     // ITR1. Thereafter TIM2 counts TIM1 updates on ITR0, dividing 5 kHz by 5.
//     TIM_TypeDef *const pwmTimers[] = {TIM1, TIM8, TIM20};
//     for (auto *timer : pwmTimers) {
//         LL_TIM_SetTriggerInput(timer, LL_TIM_TS_ITR1);
//         LL_TIM_SetSlaveMode(timer, LL_TIM_SLAVEMODE_TRIGGER);
//     }
//     LL_TIM_SetTriggerOutput(TIM1, LL_TIM_TRGO_UPDATE);
//     LL_TIM_SetTriggerInput(TIM2, LL_TIM_TS_ITR0);
//     LL_TIM_SetClockSource(TIM2, LL_TIM_CLOCKSOURCE_EXT_MODE1);
//     LL_TIM_SetTriggerOutput(TIM2, LL_TIM_TRGO_RESET);
//     LL_TIM_SetUpdateSource(TIM2, LL_TIM_UPDATESOURCE_COUNTER);

//     // Discard the UIF flags left by MX initialization. URS keeps the single
//     // TIM2 startup pulse from counting as the first main-loop deadline.
//     LL_TIM_ClearFlag_UPDATE(TIM1);
//     LL_TIM_ClearFlag_UPDATE(TIM2);
//     LL_TIM_EnableIT_UPDATE(TIM1);
//     LL_TIM_EnableIT_UPDATE(TIM2);
//     LL_TIM_EnableCounter(TIM2);
//     LL_TIM_GenerateEvent_UPDATE(TIM2);
// }

// } // namespace

// void App_Init(void)
// {
//     App_InitSensorEvents();
//     startPwmClock();
//     aligning = gimbal::beginMotorAlignment();
//     alignmentStart = mainTicks;
// }

// void App_OnMainTick(void)
// {
//     mainTicks = mainTicks + 1U;
// }

// void App_RunOnce(void)
// {
//     const uint32_t tick = mainTicks;
//     const uint32_t elapsed = tick - servicedTick;
//     if (elapsed == 0) {
//         return;
//     }
//     servicedTick = tick;

//     bool calibrationFinished = false;
//     if (aligning && tick - alignmentStart >= alignmentMilliseconds) {
//         aligning = false;
//         calibrationFinished = gimbal::finishMotorCalibration();
//     }

//     const unsigned next = 1U - activeSlot.load(std::memory_order_relaxed);
//     commands[next] = gimbal::calculateMotorCommands(elapsed);
//     activeSlot.store(next, std::memory_order_release);
//     if (calibrationFinished) {
//         calibrated.store(true, std::memory_order_release);
//     }
// }

// void App_OnFocTick(void)
// {
//     if (!calibrated.load(std::memory_order_acquire)) {
//         return;
//     }
//     const auto &current = commands[activeSlot.load(std::memory_order_acquire)];
//     for (Axis axis : axes) {
//         if (gimbal::tryUpdatePosition(axis)) {
//             gimbal::updateFoc(axis, current.voltage[static_cast<unsigned>(axis)]);
//         }
//     }
// }
