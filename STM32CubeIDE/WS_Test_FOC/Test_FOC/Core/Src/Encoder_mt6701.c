#include "Encoder_mt6701.h"

static const uint8_t TxData[3] = {0xFF, 0xFF, 0xFF};
static uint8_t RxData[3]= {0};
uint16_t GetAngle()
{
	HAL_GPIO_WritePin(CS_SPI2_GPIO_Port, CS_SPI2_Pin, GPIO_PIN_RESET); // Chip select
	HAL_SPI_TransmitReceive(&hspi2, TxData, RxData, 3, 5);
	HAL_GPIO_WritePin(CS_SPI2_GPIO_Port, CS_SPI2_Pin, GPIO_PIN_SET);
	return  (((RxData[0] & 0x3F) << 8) | RxData[1]);
}

