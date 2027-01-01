#pragma once


#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    APP_SPI1_RX, APP_SPI1_TX, APP_SPI2_RX, APP_SPI2_TX,
    APP_USART1_RX, APP_USART1_TX, APP_USART2_RX, APP_USART2_TX,
    APP_USART3_RX, APP_USART3_TX
} SensorDmaStream;

void App_Init(void);
void App_RunOnce(void);
void App_InitSensorEvents(void);
void App_OnImu1Ready(void);
void App_OnImu2Ready(void);
void App_OnSensorDmaIrq(SensorDmaStream stream);
void App_OnFocTick(void);
void App_OnMainTick(void);

#ifdef __cplusplus
}
#endif
