#include "encoders.h"

namespace gimbal {
NCS32100 encoders[3];
}

namespace {
// CubeMX configures TIM3 for 170 MHz / (16 + 1), ARR = 65535.
constexpr uint32_t ticksPerUs = 10;
constexpr uint32_t period = NCS32100::samplePeriodUs * ticksPerUs;
constexpr uint32_t powerUpUs = 50000; // TND6377/D, Table 1
}

void App_InitEncoders(void)
{
    if (!gimbal::encoders[0].begin(USART1) ||
        !gimbal::encoders[1].begin(USART2) ||
        !gimbal::encoders[2].begin(USART3)) {
        Error_Handler();
    }

    // Serialize transfer start/timeout with the six encoder DMA handlers.
    NVIC_SetPriority(TIM3_IRQn, NVIC_GetPriority(DMA1_Channel5_IRQn));
    LL_TIM_OC_SetCompareCH1(TIM3, period);
    LL_TIM_ClearFlag_CC1(TIM3);
    LL_TIM_EnableIT_CC1(TIM3);
    LL_TIM_EnableCounter(TIM3);
}

void App_OnEncoderTimer(void)
{
    static uint16_t previous = 0;
    static uint32_t nowUs = 0;
    static uint32_t warmup = powerUpUs / NCS32100::samplePeriodUs;

    LL_TIM_ClearFlag_CC1(TIM3);
    const uint16_t deadline = LL_TIM_OC_GetCompareCH1(TIM3);
    const uint16_t now = LL_TIM_GetCounter(TIM3);
    const uint16_t late = now - deadline;
    // Retain the compare phase across counter rollover. After a delayed IRQ,
    // schedule from now so the next command cannot cut short the idle gap.
    const uint16_t base = late > 5U * ticksPerUs ? now : deadline;
    LL_TIM_OC_SetCompareCH1(TIM3, uint16_t(base + period));

    const uint16_t elapsed = now - previous;
    previous = now;
    nowUs += (elapsed + ticksPerUs / 2U) / ticksPerUs;
    if (warmup && --warmup) {
        return;
    }
    for (auto &encoder : gimbal::encoders) {
        encoder.tryStartRead(nowUs);
    }
}

void App_OnEncoderDmaIrq(unsigned index)
{
    gimbal::encoders[index].onDmaIrq();
}
