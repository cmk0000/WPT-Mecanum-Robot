#ifndef NRF24_RX_TEST_H
#define NRF24_RX_TEST_H

#include "stm32g4xx_hal.h"
#include "nrf24_link.h"

void Nrf24RxTest_Init(SPI_HandleTypeDef *spi);
void Nrf24RxTest_HandleRequest(void);
void Nrf24RxTest_Poll(void);
void Nrf24Rx_SendStart(void);
void Nrf24Rx_SendAlignmentReport(Nrf24AlignmentOutcome outcome, uint16_t vbus_mv, bool vbus_valid);
void Nrf24Rx_SendChargeRequest(Nrf24ChargeState state, uint16_t token);
bool Nrf24Rx_TakeChargeReply(Nrf24ChargeMessage *reply);
bool Nrf24Rx_StartReady(void);
bool Nrf24Rx_StartFailed(void);
void Nrf24Rx_RequestSample(void);
bool Nrf24Rx_GetSessionSample(Nrf24PowerSample *sample);

#endif
