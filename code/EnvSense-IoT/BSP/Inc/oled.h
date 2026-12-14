#ifndef __OLED_H__
#define __OLED_H__

#include <stdint.h>
#include "main.h"

#define OLED_PORT GPIOB
#define OLED_SCL GPIO_PIN_8
#define OLED_SDA GPIO_PIN_9
#define OLED_ADDR 0x78

void SCL_H(void);
void SCL_L(void);
void SDA_H(void);
void SDA_L(void);
void OLED_Delay(void);
void I2C_Start(void);
void I2C_Stop(void);
void I2C_SendByte(uint8_t Byte);

void OLED_WriteCommand(uint8_t Command);
void OLED_WriteData(uint8_t Data);
void OLED_SetCursor(uint8_t Y, uint8_t X);
void OLED_Init(void);
void OLED_Clear(void);
void OLED_ShowChar(uint8_t Line, uint8_t Column, char Char);
void OLED_ShowString(uint8_t Line, uint8_t Column, char *String);
void OLED_ShowChinese(uint8_t Line, uint8_t Column, uint8_t Index);
void OLED_ShowCelsius(uint8_t Line, uint8_t Column);
void OLED_ShowNum(uint8_t Line, uint8_t Column, uint32_t Number, uint8_t Length);
void OLED_ShowSignedNum(uint8_t Line, uint8_t Column, int32_t Number, uint8_t Length);
void OLED_ShowHexNum(uint8_t Line, uint8_t Column, uint32_t Number, uint8_t Length);
void OLED_ShowBinNum(uint8_t Line, uint8_t Column, uint32_t Number, uint8_t Length);

#endif
