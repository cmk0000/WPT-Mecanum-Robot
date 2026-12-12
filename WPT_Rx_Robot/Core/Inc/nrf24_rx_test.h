#ifndef NRF24_RX_TEST_H
#define NRF24_RX_TEST_H

#include "stm32g4xx_hal.h"

void Nrf24RxTest_Init(SPI_HandleTypeDef *spi);
void Nrf24RxTest_HandleRequest(void);
void Nrf24RxTest_Poll(void);

#endif
