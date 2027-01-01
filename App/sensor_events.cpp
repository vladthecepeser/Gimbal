// #include "app.h"
// #include "Motor_IMU.hpp"
// #include "main.h"
// #include <atomic>

// namespace {

// struct DmaRoute {
//     DMA_TypeDef *controller;
//     uint32_t channel;
// };

// // Matches the CubeMX DMAMUX assignments in spi.c and usart.c.
// const DmaRoute routes[] = {
//     {DMA1, LL_DMA_CHANNEL_1}, {DMA1, LL_DMA_CHANNEL_2}, // SPI1
//     {DMA1, LL_DMA_CHANNEL_3}, {DMA1, LL_DMA_CHANNEL_4}, // SPI2
//     {DMA1, LL_DMA_CHANNEL_5}, {DMA1, LL_DMA_CHANNEL_6}, // USART1
//     {DMA1, LL_DMA_CHANNEL_7}, {DMA1, LL_DMA_CHANNEL_8}, // USART2
//     {DMA2, LL_DMA_CHANNEL_1}, {DMA2, LL_DMA_CHANNEL_2}, // USART3
// };

// std::atomic<bool> sensorsReady{false};
// volatile bool pendingRead[2]{};

// // Both EXTI lines and the four SPI DMA channels share a preemption priority.
// // Each IMU can have an active read and a coalesced request for its newest data.
// void servicePending(gimbal::Imu imu)
// {
//     volatile bool &pending = pendingRead[static_cast<unsigned>(imu)];
//     if (sensorsReady.load(std::memory_order_acquire) && pending && gimbal::tryStartImuRead(imu)) {
//         pending = false;
//     }
// }

// } // namespace

// void App_InitSensorEvents(void)
// {
//     NVIC_DisableIRQ(EXTI3_IRQn);
//     NVIC_DisableIRQ(EXTI15_10_IRQn);
//     gimbal::initializeSensors();
//     // Replay any edge acknowledged before initialization. EXTI also latches
//     // edges during setup while the corresponding NVIC vectors are disabled.
//     if (pendingRead[0]) {
//         LL_EXTI_GenerateSWI_0_31(LL_EXTI_LINE_3);
//     }
//     if (pendingRead[1]) {
//         LL_EXTI_GenerateSWI_0_31(LL_EXTI_LINE_12);
//     }
//     sensorsReady.store(true, std::memory_order_release);
//     NVIC_EnableIRQ(EXTI3_IRQn);
//     NVIC_EnableIRQ(EXTI15_10_IRQn);
// }

// void App_OnImu1Ready(void)
// {
//     pendingRead[0] = true;
//     servicePending(gimbal::Imu::imu1);
// }

// void App_OnImu2Ready(void)
// {
//     pendingRead[1] = true;
//     servicePending(gimbal::Imu::imu2);
// }

// void App_OnSensorDmaIrq(SensorDmaStream stream)
// {
//     const DmaRoute &route = routes[stream];
//     // Each channel occupies four ISR/IFCR bits. Acknowledge only enabled
//     // events present in this snapshot, before the hook can rearm the channel.
//     const unsigned shift = 4U * route.channel;
//     const uint32_t flags = route.controller->ISR >> shift;
//     const gimbal::DmaEvents events{
//         (flags & DMA_ISR_HTIF1) && LL_DMA_IsEnabledIT_HT(route.controller, route.channel),
//         (flags & DMA_ISR_TCIF1) && LL_DMA_IsEnabledIT_TC(route.controller, route.channel),
//         (flags & DMA_ISR_TEIF1) && LL_DMA_IsEnabledIT_TE(route.controller, route.channel)
//     };
//     const uint32_t ack = (events.half ? DMA_IFCR_CHTIF1 : 0U)
//                        | (events.complete ? DMA_IFCR_CTCIF1 : 0U)
//                        | (events.error ? DMA_IFCR_CTEIF1 : 0U);
//     if (ack == 0) {
//         return;
//     }
//     route.controller->IFCR = ack << shift;
//     gimbal::onSensorDma(stream, events);
//     if (stream == APP_SPI1_RX || stream == APP_SPI1_TX) {
//         servicePending(gimbal::Imu::imu1);
//     } else if (stream == APP_SPI2_RX || stream == APP_SPI2_TX) {
//         servicePending(gimbal::Imu::imu2);
//     }
// }
