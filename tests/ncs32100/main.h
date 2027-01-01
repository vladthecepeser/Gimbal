#pragma once

// Host stand-ins for the STM32 LL calls used by the encoder firmware.
#include <cassert>
#include <cstdint>
#include <cstdlib>

struct USART_TypeDef {
    uint32_t ISR{};
    uint8_t receive{}, transmit{};
    bool rx{}, tx{};
};
struct DMA_TypeDef {
    struct Channel {
        uintptr_t source{}, destination{};
        unsigned length{};
        bool enabled{}, tc{}, te{};
    } channels[8];
    uint32_t ISR{};
};
struct TIM_TypeDef { uint16_t counter{}, compare{}; };
inline USART_TypeDef uart[3];
inline USART_TypeDef *const USART1 = &uart[0], *const USART2 = &uart[1], *const USART3 = &uart[2];
inline DMA_TypeDef dma[2];
inline DMA_TypeDef *const DMA1 = &dma[0], *const DMA2 = &dma[1];
inline TIM_TypeDef timer, *const TIM3 = &timer;

constexpr unsigned LL_DMA_CHANNEL_1 = 0, LL_DMA_CHANNEL_2 = 1, LL_DMA_CHANNEL_5 = 4,
                   LL_DMA_CHANNEL_6 = 5, LL_DMA_CHANNEL_7 = 6, LL_DMA_CHANNEL_8 = 7;
constexpr unsigned LL_DMA_DIRECTION_PERIPH_TO_MEMORY = 0, LL_DMA_DIRECTION_MEMORY_TO_PERIPH = 1;
constexpr unsigned LL_DMA_ISR_TCIF1 = 2, LL_DMA_ISR_TEIF1 = 8, LL_DMA_IFCR_CGIF1 = 1;
constexpr unsigned LL_USART_DMA_REG_DATA_RECEIVE = 1, LL_USART_DMA_REG_DATA_TRANSMIT = 0;
constexpr unsigned LL_USART_ISR_PE = 1, LL_USART_ISR_FE = 2, LL_USART_ISR_NE = 4,
                   LL_USART_ISR_ORE = 8, LL_USART_ISR_TC = 64;
constexpr unsigned LL_USART_ICR_PECF = 1, LL_USART_ICR_FECF = 2, LL_USART_ICR_NECF = 4,
                   LL_USART_ICR_ORECF = 8, LL_USART_ICR_TCCF = 64;

inline void LL_DMA_ConfigAddresses(DMA_TypeDef *d, unsigned c, uintptr_t src, uintptr_t dst, unsigned)
{
    d->channels[c].source = src;
    d->channels[c].destination = dst;
}
inline void LL_DMA_SetDataLength(DMA_TypeDef *d, unsigned c, unsigned n)
{
    assert(!d->channels[c].enabled);
    d->channels[c].length = n;
}
inline void clearFlags(DMA_TypeDef *d, uint32_t flags)
{
    // Each CGIF clears the four flags of just its channel.
    d->ISR &= ~(flags * 0xFU);
}
#define LL_DMA_ReadReg(d, reg) ((d)->reg)
#define LL_DMA_WriteReg(d, reg, bits) clearFlags(d, bits)
inline bool LL_DMA_IsEnabledChannel(DMA_TypeDef *d, unsigned c) { return d->channels[c].enabled; }
inline void LL_DMA_EnableChannel(DMA_TypeDef *d, unsigned c) { d->channels[c].enabled = true; }
inline void LL_DMA_DisableChannel(DMA_TypeDef *d, unsigned c) { d->channels[c].enabled = false; }
inline bool LL_DMA_IsEnabledIT_TC(DMA_TypeDef *d, unsigned c) { return d->channels[c].tc; }
inline void LL_DMA_EnableIT_TC(DMA_TypeDef *d, unsigned c) { d->channels[c].tc = true; }
inline void LL_DMA_EnableIT_TE(DMA_TypeDef *d, unsigned c) { d->channels[c].te = true; }

inline uintptr_t LL_USART_DMA_GetRegAddr(USART_TypeDef *u, unsigned reg)
{
    return reinterpret_cast<uintptr_t>(reg ? &u->receive : &u->transmit);
}
#define LL_USART_ReadReg(u, reg) ((u)->reg)
#define LL_USART_WriteReg(u, reg, bits) ((u)->ISR &= ~(bits))
inline bool LL_USART_IsEnabled(USART_TypeDef *) { return true; }
inline void LL_USART_RequestRxDataFlush(USART_TypeDef *) {}
inline void LL_USART_DisableDMAReq_TX(USART_TypeDef *u) { u->tx = false; }
inline void LL_USART_DisableDMAReq_RX(USART_TypeDef *u) { u->rx = false; }
inline void LL_USART_EnableDMAReq_RX(USART_TypeDef *u) { u->rx = true; }
inline void LL_USART_EnableDMAReq_TX(USART_TypeDef *u) { assert(u->rx); u->tx = true; }

inline uint32_t mask;
inline uint32_t __get_PRIMASK() { return mask; }
inline void __disable_irq() { mask = 1; }
inline void __set_PRIMASK(uint32_t m) { mask = m; }
inline void __DMB() {}
inline void Error_Handler() { std::abort(); }
constexpr int TIM3_IRQn = 0, DMA1_Channel5_IRQn = 1;
inline void NVIC_SetPriority(int, int) {}
inline int NVIC_GetPriority(int) { return 4; }
inline void LL_TIM_ClearFlag_CC1(TIM_TypeDef *) {}
inline void LL_TIM_EnableIT_CC1(TIM_TypeDef *) {}
inline void LL_TIM_EnableCounter(TIM_TypeDef *) {}
inline void LL_TIM_OC_SetCompareCH1(TIM_TypeDef *t, uint16_t v) { t->compare = v; }
inline uint16_t LL_TIM_OC_GetCompareCH1(TIM_TypeDef *t) { return t->compare; }
inline uint16_t LL_TIM_GetCounter(TIM_TypeDef *t) { return t->counter; }
