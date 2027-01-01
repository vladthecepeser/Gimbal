#pragma once

#ifdef __cplusplus
#include "NCS32100.hpp"

namespace gimbal {
// Indexed by physical port, USART1, USART2, USART3. No axis wiring assumed.
extern NCS32100 encoders[3];
}

extern "C" {
#endif

void App_InitEncoders(void);
void App_OnEncoderTimer(void);
void App_OnEncoderDmaIrq(unsigned index);

#ifdef __cplusplus
}
#endif
