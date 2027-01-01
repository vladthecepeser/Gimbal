#pragma once

#include "main.h"
#include <cstdint>

class NCS32100
{
public:
    static constexpr uint32_t samplePeriodUs = 100;

    enum class Error
    {
        NoSample,
        None,
        Timeout,
        Uart,
        Dma,
        Crc,
        Status,
        Command
    };

    struct Sample
    {
        Error error = Error::NoSample;
        uint8_t status = 0;
        uint32_t position = 0;
        float theta = 0.0f;
        float thetaFiltered = 0.0f;
        float omegaFiltered = 0.0f;
        uint32_t sequence = 0;

        bool valid() const
        {
            return error == Error::None;
        }
    };

    NCS32100() = default;

    bool begin(USART_TypeDef *uart);
    bool tryStartRead(uint32_t nowUs);
    void onDmaIrq();

    Sample getSample() const;
    uint32_t getPosition() const
    {
        return getSample().position;
    }
    float getTheta() const
    {
        return getSample().theta;
    }
    float getThetaFiltered() const
    {
        return getSample().thetaFiltered;
    }
    float getOmegaFiltered() const
    {
        return getSample().omegaFiltered;
    }

private:
    USART_TypeDef *uart_ = nullptr;
    DMA_TypeDef *dma_ = nullptr;
    uint32_t rx_ = 0;
    uint32_t tx_ = 0;
    uint32_t lastStartUs_ = 0;
    bool started_ = false;
    bool pending_ = false;
    bool tracking_ = false;

    uint8_t command_ = 0x02;
    uint8_t reply_[6] = {};
    Sample sample_;

    void stopDma();
    void finishRead(Error error);
    Error decodeReply(Sample &next) const;
    void updatePll(Sample &next) const;
};
