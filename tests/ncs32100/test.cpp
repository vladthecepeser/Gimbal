#include "encoders.h"
#include <cassert>
#include <cmath>
#include <cstdio>

using gimbal::encoders;
using Error = NCS32100::Error;
constexpr float pi = 3.141592654f;
constexpr float scale = (2.0f * pi) / (1U << 20);

static void tick(unsigned late = 0)
{
    timer.counter = timer.compare + late;
    App_OnEncoderTimer();
}

// Follow the addresses programmed by the production driver, including TX.
static void reply(unsigned port, uint32_t position, uint8_t status = 0,
                  uint8_t echo = 2, bool badCrc = false)
{
    auto &u = uart[port];
    auto &d = port == 2 ? *DMA2 : *DMA1;
    const unsigned channel = port == 2 ? 0 : 4 + 2 * port;
    auto &rx = d.channels[channel];
    auto &tx = d.channels[channel + 1];
    assert(u.rx && u.tx && rx.enabled && tx.enabled);
    assert(rx.tc && rx.te && tx.te && !tx.tc);
    assert(rx.length == 6 && tx.length == 1);
    assert(tx.destination == uintptr_t(&u.transmit) && rx.source == uintptr_t(&u.receive));
    assert(*reinterpret_cast<uint8_t *>(tx.source) == 0x02);
    auto *data = reinterpret_cast<uint8_t *>(rx.destination);
    data[0] = echo;
    data[1] = status;
    data[2] = position;
    data[3] = position >> 8;
    data[4] = position >> 16;
    data[5] = echo ^ status ^ data[2] ^ data[3] ^ data[4] ^ badCrc;
    u.ISR |= LL_USART_ISR_TC;
    d.ISR |= LL_DMA_ISR_TCIF1 << (4 * channel);
    App_OnEncoderDmaIrq(port);
    assert(!u.rx && !u.tx && !rx.enabled && !tx.enabled);
    assert((d.ISR & (0xffU << (4 * channel))) == 0);
}

int main()
{
    auto &a = encoders[0];
    auto &b = encoders[1];
    auto &c = encoders[2];
    assert(!a.tryStartRead(0) && !a.begin(nullptr));
    App_InitEncoders();
    NCS32100 duplicate;
    assert(!duplicate.begin(USART1));
    for (int i = 1; i < 500; ++i) {
        tick();
        assert(!uart[0].tx && !uart[1].tx && !uart[2].tx);
    }
    tick();
    assert(!a.tryStartRead(50010));
    DMA1->ISR = (2U << 20) | (2U << 24); // TX1 and RX2 complete
    App_OnEncoderDmaIrq(0);
    assert(a.getSample().error == Error::NoSample && uart[0].rx);
    reply(0, 0x62626); // Manual Table 16
    assert(DMA1->ISR == (2U << 24));
    reply(2, 0xfffff);
    reply(1, 0x7ffff);
    assert(a.getPosition() == 402982 && std::abs(a.getTheta() - 2.41471f) < 0.00001f);
    assert(a.getOmegaFiltered() == 0 && a.getThetaFiltered() == a.getTheta());
    assert(c.getThetaFiltered() < 0 && c.getThetaFiltered() > -0.00001f);

    tick();
    reply(0, 0x62726);
    reply(1, 0x80001);
    reply(2, 0);
    const float wn = 2.0f * pi * 100.0f;
    const float e = a.getTheta() - 402982 * scale;
    const auto first = a.getSample();
    assert(std::abs(first.omegaFiltered - 0.0001f * wn * wn * e) < 1e-6f);
    assert(std::abs(first.thetaFiltered - (402982 * scale + 0.0001f * 1.414f * wn * e)) < 1e-6f);
    assert(b.getOmegaFiltered() > 0 && b.getOmegaFiltered() < 0.001f);
    assert(c.getOmegaFiltered() > 0 && c.getOmegaFiltered() < 0.001f);
    App_OnEncoderDmaIrq(0); // duplicate IRQ and repeated getters cannot advance the PLL
    assert(a.getOmegaFiltered() == first.omegaFiltered && a.getSample().sequence == 2);

    tick();
    reply(0, 123, 0, 2, true);
    reply(1, 123, 0x10);
    reply(2, 123, 0, 0xda);
    assert(a.getSample().error == Error::Crc && a.getPosition() == 0x62726);
    assert(b.getSample().error == Error::Status && b.getSample().status == 0x10);
    assert(c.getSample().error == Error::Command);
    tick();
    reply(0, 0, 1); // information bits alone don't invalidate the frame
    assert(a.getSample().valid() && a.getOmegaFiltered() == 0 && a.getSample().sequence == 3);
    DMA1->ISR |= LL_DMA_ISR_TEIF1 << 28;
    App_OnEncoderDmaIrq(1);
    assert(b.getSample().error == Error::Dma);
    uart[2].ISR |= LL_USART_ISR_FE;
    reply(2, 123);
    assert(c.getSample().error == Error::Uart);

    tick();
    uart[1].ISR |= LL_USART_ISR_ORE;
    tick(); // no responses
    assert(a.getSample().error == Error::Timeout && b.getSample().error == Error::Uart);
    for (uint32_t i = 0; i < 2000; ++i) {
        if (i) tick();
        reply(0, (i * 1024) & 0xfffff);
        reply(1, (-i * 1024) & 0xfffff);
        reply(2, 0xabcde);
        assert(std::abs(a.getThetaFiltered()) <= pi && std::abs(b.getThetaFiltered()) <= pi);
    }
    assert(std::abs(a.getOmegaFiltered() - 1024 * scale * 10000) < 0.01f);
    assert(std::abs(b.getOmegaFiltered() + 1024 * scale * 10000) < 0.01f);
    assert(c.getOmegaFiltered() == 0);

    tick(1300); // missed deadline, reschedule without an immediate second command
    assert(uint16_t(timer.compare - timer.counter) == 1000);
    reply(0, 0x40000);
    assert(a.getThetaFiltered() == pi / 2 && a.getOmegaFiltered() == 0);
    mask = 1;
    assert(a.tryStartRead(UINT32_MAX - 49));
    reply(0, 1024);
    assert(!a.tryStartRead(5) && a.tryStartRead(50));
    reply(0, 2048);
    assert(a.getOmegaFiltered() > 0 && mask == 1);
    std::puts("NCS32100 DMA, timing, fault recovery and PLL tests passed");
}
