#ifndef __ACTUATOR_H__
#define __ACTUATOR_H__

#include <stdint.h>

void Actuator_Init(void);

void Actuator_SetMotor(uint8_t on);
void Actuator_SetHumidifier(uint8_t on);
void Actuator_SetBuzzer(uint8_t on);

uint8_t Actuator_GetMotor(void);
uint8_t Actuator_GetHumidifier(void);
uint8_t Actuator_GetBuzzer(void);

uint8_t Key_Motor_Scan(void);
uint8_t Key_Humidifier_IsPressed(void);

#endif
