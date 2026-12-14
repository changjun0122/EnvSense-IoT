#ifndef __ADC_SENSOR_H__
#define __ADC_SENSOR_H__

#include <stdint.h>

void ADC_Sensor_Init(void);
void ADC_Sensor_Sample(void);
uint8_t ADC_Sensor_IsValid(void);

uint16_t ADC_Sensor_GetLight(void);
uint16_t ADC_Sensor_GetSmoke(void);
uint16_t ADC_Sensor_GetAir(void);
uint16_t ADC_Sensor_GetCurrentMa(void);
uint16_t ADC_Sensor_GetRaw(uint8_t index);

#endif
