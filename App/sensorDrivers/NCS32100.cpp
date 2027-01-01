#include "NCS32100.hpp"

namespace {
constexpr float pi = 3.141592654f;
constexpr float twoPi = 2.0f * pi;
constexpr float radiansPerCount = twoPi / (1U << 20);
constexpr float dt = NCS32100::samplePeriodUs * 1.0e-6f;
constexpr float wn = twoPi * 100.0f;
constexpr float kp = 2.0f * 0.707f * wn;
constexpr float ki = wn * wn;

// TND6377/D, Table 1. At 2.5 Mbaud, 7 bytes including the request take
// 28 us. Allow 3.5 us turnaround and 62.5 us idle after the last reply byte.
constexpr uint32_t minPeriodUs = 95;
constexpr uint32_t uartErrors = LL_USART_ISR_FE | LL_USART_ISR_NE |
                                LL_USART_ISR_ORE | LL_USART_ISR_PE;

float wrapPi(float angle)
{
    if (angle > pi) {
        angle -= twoPi;
    } else if (angle < -pi) {
        angle += twoPi;
    }
    return angle;
}

// LL channel numbers are zero-based. Each channel owns four ISR/IFCR bits.
constexpr uint32_t channelFlag(uint32_t flag, uint32_t channel)
{
    return flag << (4U * channel);
}
} // namespace

bool NCS32100::begin(USART_TypeDef *uart)
{
    if (uart_) {
        return false;
    }
    // The generated usart.c sets up DMAMUX, normal byte transfers, 8N1
    // and hardware driver enable. The transceiver must suppress local echo.
    if (uart == USART1) {
        dma_ = DMA1;
        rx_ = LL_DMA_CHANNEL_5;
        tx_ = LL_DMA_CHANNEL_6;
    } else if (uart == USART2) {
        dma_ = DMA1;
        rx_ = LL_DMA_CHANNEL_7;
        tx_ = LL_DMA_CHANNEL_8;
    } else if (uart == USART3) {
        dma_ = DMA2;
        rx_ = LL_DMA_CHANNEL_1;
        tx_ = LL_DMA_CHANNEL_2;
    } else {
        return false;
    }
    if (!LL_USART_IsEnabled(uart) || LL_DMA_IsEnabledChannel(dma_, rx_) ||
        LL_DMA_IsEnabledChannel(dma_, tx_) || LL_DMA_IsEnabledIT_TC(dma_, rx_)) {
        return false;
    }
    uart_ = uart;
    stopDma();
    LL_DMA_ConfigAddresses(dma_, rx_, LL_USART_DMA_GetRegAddr(uart_, LL_USART_DMA_REG_DATA_RECEIVE),
                           reinterpret_cast<uintptr_t>(reply_), LL_DMA_DIRECTION_PERIPH_TO_MEMORY);
    LL_DMA_ConfigAddresses(dma_, tx_, reinterpret_cast<uintptr_t>(&command_),
                           LL_USART_DMA_GetRegAddr(uart_, LL_USART_DMA_REG_DATA_TRANSMIT),
                           LL_DMA_DIRECTION_MEMORY_TO_PERIPH);
    LL_DMA_EnableIT_TE(dma_, rx_);
    LL_DMA_EnableIT_TE(dma_, tx_);
    LL_DMA_EnableIT_TC(dma_, rx_);
    return true;
}

void NCS32100::stopDma()
{
    LL_USART_DisableDMAReq_TX(uart_);
    LL_USART_DisableDMAReq_RX(uart_);
    LL_DMA_DisableChannel(dma_, tx_);
    LL_DMA_DisableChannel(dma_, rx_);
    LL_DMA_WriteReg(dma_, IFCR, channelFlag(LL_DMA_IFCR_CGIF1, rx_) |
                                 channelFlag(LL_DMA_IFCR_CGIF1, tx_));
}

bool NCS32100::tryStartRead(uint32_t nowUs)
{
    const uint32_t elapsed = nowUs - lastStartUs_;
    if (!uart_ || (started_ && elapsed < minPeriodUs)) {
        return false;
    }

    // A missing or truncated reply cannot hold the channel across ticks.
    if (pending_) {
        finishRead((LL_USART_ReadReg(uart_, ISR) & uartErrors) ? Error::Uart : Error::Timeout);
    }
    // A missed period breaks the fixed-dt assumption. Seed on the next reply.
    if (elapsed > samplePeriodUs + samplePeriodUs / 2U) {
        tracking_ = false;
    }
    started_ = true;
    lastStartUs_ = nowUs;
    pending_ = true;

    LL_USART_RequestRxDataFlush(uart_);
    LL_USART_WriteReg(uart_, ICR, LL_USART_ICR_FECF | LL_USART_ICR_NECF |
                                  LL_USART_ICR_ORECF | LL_USART_ICR_PECF | LL_USART_ICR_TCCF);
    LL_DMA_SetDataLength(dma_, rx_, sizeof(reply_));
    LL_DMA_SetDataLength(dma_, tx_, sizeof(command_));
    // Arm RX before sending. The encoder can start replying only 2.5 us
    // after the stop bit. Hardware DE handles the turnaround independently.
    __DMB();
    LL_DMA_EnableChannel(dma_, rx_);
    LL_USART_EnableDMAReq_RX(uart_);
    LL_DMA_EnableChannel(dma_, tx_);
    LL_USART_EnableDMAReq_TX(uart_);
    return true;
}

void NCS32100::onDmaIrq()
{
    if (!pending_) {
        return;
    }
    const uint32_t flags = LL_DMA_ReadReg(dma_, ISR);
    if (flags & (channelFlag(LL_DMA_ISR_TEIF1, rx_) | channelFlag(LL_DMA_ISR_TEIF1, tx_))) {
        finishRead(Error::Dma);
    } else if (flags & channelFlag(LL_DMA_ISR_TCIF1, rx_)) {
        const uint32_t uartStatus = LL_USART_ReadReg(uart_, ISR);
        if ((uartStatus & uartErrors) || !(uartStatus & LL_USART_ISR_TC)) {
            finishRead(Error::Uart);
        } else {
            finishRead(Error::None);
        }
    }
}

void NCS32100::finishRead(Error error)
{
    stopDma();
    pending_ = false;
    __DMB();

    Sample next = sample_;
    next.error = error == Error::None ? decodeReply(next) : error;
    if (next.valid()) {
        updatePll(next);
        ++next.sequence;
    }
    tracking_ = next.valid();

    // A higher-priority control ISR may read during publication. Mask only
    // the struct copy, leaving the packet checks and PLL preemptible.
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    sample_ = next;
    __set_PRIMASK(mask);
}

NCS32100::Error NCS32100::decodeReply(Sample &next) const
{
    // TND6377/D, Tables 4-6 and Fig. 12. For G(x) = x^8 + 1 the bytewise
    // XOR of the echo, status, data and CRC must be zero.
    if (reply_[0] != command_) {
        return Error::Command;
    }
    uint8_t crc = 0;
    for (uint8_t byte : reply_) {
        crc ^= byte;
    }
    if (crc != 0) {
        return Error::Crc;
    }
    next.status = reply_[1];
    if (next.status & 0xF0U) { // Low four bits are informational.
        return Error::Status;
    }
    next.position = reply_[2] | (uint32_t(reply_[3]) << 8) |
                    (uint32_t(reply_[4] & 0x0FU) << 16);
    next.theta = next.position * radiansPerCount;
    return Error::None;
}

void NCS32100::updatePll(Sample &next) const
{
    const float measured = wrapPi(next.theta);
    if (!tracking_) {
        next.thetaFiltered = measured;
        next.omegaFiltered = 0.0f;
        return;
    }
    const float error = wrapPi(measured - next.thetaFiltered);
    next.thetaFiltered = wrapPi(next.thetaFiltered + dt * (next.omegaFiltered + kp * error));
    next.omegaFiltered += dt * ki * error;
}

NCS32100::Sample NCS32100::getSample() const
{
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    const Sample result = sample_;
    __set_PRIMASK(mask);
    return result;
}
