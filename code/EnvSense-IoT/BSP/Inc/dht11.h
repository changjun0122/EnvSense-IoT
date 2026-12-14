#ifndef __DHT11_H__
#define __DHT11_H__

#include <stdint.h>

typedef struct
{
  uint8_t humi_int;
  uint8_t humi_dec;
  uint8_t temp_int;
  uint8_t temp_dec;
} DHT11_Data_t;

typedef enum
{
  DHT11_BUSY,
  DHT11_OK,
  DHT11_ERROR
} DHT11_Status_t;

void DHT11_Init(void);
void DHT11_Start(uint32_t now);
DHT11_Status_t DHT11_Poll(uint32_t now, DHT11_Data_t *data);

#endif
