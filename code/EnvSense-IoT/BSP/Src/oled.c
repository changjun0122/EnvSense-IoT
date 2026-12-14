#include "main.h"
#include "oled.h"
#include "OLED_Font.h"

void SCL_H(void)
{
  HAL_GPIO_WritePin(OLED_PORT, OLED_SCL, GPIO_PIN_SET);
}

void SCL_L(void)
{
  HAL_GPIO_WritePin(OLED_PORT, OLED_SCL, GPIO_PIN_RESET);
}

void SDA_H(void)
{
  HAL_GPIO_WritePin(OLED_PORT, OLED_SDA, GPIO_PIN_SET);
}

void SDA_L(void)
{
  HAL_GPIO_WritePin(OLED_PORT, OLED_SDA, GPIO_PIN_RESET);
}

void OLED_Delay(void)
{
  volatile uint8_t i = 10;
  while (i--)
  {
  }
}

void I2C_Start(void)
{
  SDA_H();
  SCL_H();
  OLED_Delay();
  SDA_L();
  OLED_Delay();
  SCL_L();
}

void I2C_Stop(void)
{
  SDA_L();
  SCL_H();
  OLED_Delay();
  SDA_H();
  OLED_Delay();
}

void I2C_SendByte(uint8_t Byte)
{
  uint8_t i;

  for (i = 0; i < 8; i++)
  {
    if (Byte & (0x80 >> i))
    {
      SDA_H();
    }
    else
    {
      SDA_L();
    }
    OLED_Delay();
    SCL_H();
    OLED_Delay();
    SCL_L();
  }

  SDA_H();
  OLED_Delay();
  SCL_H();
  OLED_Delay();
  SCL_L();
}

void OLED_WriteCommand(uint8_t Command)
{
  I2C_Start();
  I2C_SendByte(OLED_ADDR);
  I2C_SendByte(0x00);
  I2C_SendByte(Command);
  I2C_Stop();
}

void OLED_WriteData(uint8_t Data)
{
  I2C_Start();
  I2C_SendByte(OLED_ADDR);
  I2C_SendByte(0x40);
  I2C_SendByte(Data);
  I2C_Stop();
}

static void OLED_WritePage(const uint8_t *data, uint8_t length)
{
  I2C_Start();
  I2C_SendByte(OLED_ADDR);
  I2C_SendByte(0x40);
  while (length--)
  {
    I2C_SendByte(*data++);
  }
  I2C_Stop();
}

void OLED_SetCursor(uint8_t Y, uint8_t X)
{
  OLED_WriteCommand(0xB0 | Y);
  OLED_WriteCommand(0x10 | ((X & 0xF0) >> 4));
  OLED_WriteCommand(0x00 | (X & 0x0F));
}

void OLED_Init(void)
{
  HAL_Delay(100);

  OLED_WriteCommand(0xAE);
  OLED_WriteCommand(0xD5);
  OLED_WriteCommand(0x80);
  OLED_WriteCommand(0xA8);
  OLED_WriteCommand(0x3F);
  OLED_WriteCommand(0xD3);
  OLED_WriteCommand(0x00);
  OLED_WriteCommand(0x40);
  OLED_WriteCommand(0xA1);
  OLED_WriteCommand(0xC8);
  OLED_WriteCommand(0xDA);
  OLED_WriteCommand(0x12);
  OLED_WriteCommand(0x81);
  OLED_WriteCommand(0xCF);
  OLED_WriteCommand(0xD9);
  OLED_WriteCommand(0xF1);
  OLED_WriteCommand(0xDB);
  OLED_WriteCommand(0x30);
  OLED_WriteCommand(0xA4);
  OLED_WriteCommand(0xA6);
  OLED_WriteCommand(0x8D);
  OLED_WriteCommand(0x14);
  OLED_WriteCommand(0xAF);

  OLED_Clear();
}

void OLED_Clear(void)
{
  static const uint8_t blank[128] = {0};
  uint8_t page;

  for (page = 0; page < 8; page++)
  {
    OLED_SetCursor(page, 0);
    OLED_WritePage(blank, sizeof(blank));
  }
}

void OLED_ShowChar(uint8_t Line, uint8_t Column, char Char)
{
  uint8_t page = (uint8_t)((Line - 1) * 2);
  uint8_t x = (uint8_t)((Column - 1) * 8);
  uint8_t index = (uint8_t)(Char - ' ');

  if (Line < 1 || Line > 4 || Column < 1 || Column > 16 ||
      index >= sizeof(OLED_F8x16) / sizeof(OLED_F8x16[0]))
  {
    return;
  }

  OLED_SetCursor(page, x);
  OLED_WritePage(OLED_F8x16[index], 8);

  OLED_SetCursor((uint8_t)(page + 1), x);
  OLED_WritePage(&OLED_F8x16[index][8], 8);
}

void OLED_ShowString(uint8_t Line, uint8_t Column, char *String)
{
  uint8_t i = 0;

  while (String[i] != '\0')
  {
    OLED_ShowChar(Line, (uint8_t)(Column + i), String[i]);
    i++;
  }
}

/* 16x16 汉字占两列，Column 为起始字符列 */
void OLED_ShowChinese(uint8_t Line, uint8_t Column, uint8_t Index)
{
  uint8_t page = (uint8_t)((Line - 1) * 2);
  uint8_t x = (uint8_t)((Column - 1) * 8);

  if (Line < 1 || Line > 4 || Column < 1 || Column > 15 ||
      Index >= sizeof(OLED_CN16x16) / sizeof(OLED_CN16x16[0]))
  {
    return;
  }

  OLED_SetCursor(page, x);
  OLED_WritePage(OLED_CN16x16[Index], 16);

  OLED_SetCursor((uint8_t)(page + 1), x);
  OLED_WritePage(&OLED_CN16x16[Index][16], 16);
}

void OLED_ShowCelsius(uint8_t Line, uint8_t Column)
{
  uint8_t page = (uint8_t)((Line - 1) * 2);
  uint8_t x = (uint8_t)((Column - 1) * 8);

  if (Line < 1 || Line > 4 || Column < 1 || Column > 16)
  {
    return;
  }

  OLED_SetCursor(page, x);
  OLED_WritePage(OLED_SYM_CELSIUS, 8);

  OLED_SetCursor((uint8_t)(page + 1), x);
  OLED_WritePage(&OLED_SYM_CELSIUS[8], 8);
}

static uint32_t OLED_Pow(uint32_t Base, uint32_t Exp)
{
  uint32_t result = 1;

  while (Exp--)
  {
    result *= Base;
  }

  return result;
}

void OLED_ShowNum(uint8_t Line, uint8_t Column, uint32_t Number, uint8_t Length)
{
  uint8_t i;

  for (i = 0; i < Length; i++)
  {
    OLED_ShowChar(Line, (uint8_t)(Column + i),
                  (char)(Number / OLED_Pow(10, Length - i - 1) % 10 + '0'));
  }
}

void OLED_ShowSignedNum(uint8_t Line, uint8_t Column, int32_t Number, uint8_t Length)
{
  uint8_t i;
  uint32_t magnitude;

  if (Number >= 0)
  {
    OLED_ShowChar(Line, Column, '+');
    magnitude = (uint32_t)Number;
  }
  else
  {
    OLED_ShowChar(Line, Column, '-');
    magnitude = (uint32_t)(-Number);
  }

  for (i = 0; i < Length; i++)
  {
    OLED_ShowChar(Line, (uint8_t)(Column + i + 1),
                  (char)(magnitude / OLED_Pow(10, Length - i - 1) % 10 + '0'));
  }
}

void OLED_ShowHexNum(uint8_t Line, uint8_t Column, uint32_t Number, uint8_t Length)
{
  uint8_t i;
  uint8_t single;

  for (i = 0; i < Length; i++)
  {
    single = (uint8_t)(Number / OLED_Pow(16, Length - i - 1) % 16);
    if (single < 10)
    {
      OLED_ShowChar(Line, (uint8_t)(Column + i), (char)(single + '0'));
    }
    else
    {
      OLED_ShowChar(Line, (uint8_t)(Column + i), (char)(single - 10 + 'A'));
    }
  }
}

void OLED_ShowBinNum(uint8_t Line, uint8_t Column, uint32_t Number, uint8_t Length)
{
  uint8_t i;

  for (i = 0; i < Length; i++)
  {
    OLED_ShowChar(Line, (uint8_t)(Column + i),
                  (char)(Number / OLED_Pow(2, Length - i - 1) % 2 + '0'));
  }
}
