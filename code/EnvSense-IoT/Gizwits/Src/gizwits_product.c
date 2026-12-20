/**
************************************************************
* @file         gizwits_product.c
* @brief        机智云协议用户层：数据点采集、下发事件处理、串口发送
* @note         由原 STM32F10x 标准库例程移植到 HAL 工程
***********************************************************/
#include <stdio.h>
#include <string.h>
#include "gizwits_product.h"
#include "main.h"
#include "app.h"
#include "actuator.h"
#include "adc_sensor.h"
#include "comm.h"

/** 当前数据点 */
dataPoint_t currentDataPoint;

static uint32_t s_event_count;

/**
* @brief 下发事件处理：APP/云端控制继电器
*/
int8_t gizwitsEventProcess(eventInfo_t *info, uint8_t *gizdata, uint32_t len)
{
    uint8_t i = 0;
    dataPoint_t *dataPointPtr = (dataPoint_t *)gizdata;
    moduleStatusInfo_t *wifiData = (moduleStatusInfo_t *)gizdata;
    protocolTime_t *ptime = (protocolTime_t *)gizdata;
    moduleInfo_t *ptModuleInfo = (moduleInfo_t *)gizdata;

    (void)len;

    if ((NULL == info) || (NULL == gizdata))
    {
        return -1;
    }

    for (i = 0; i < info->num; i++)
    {
        switch (info->event[i])
        {
        case EVENT_heater:
            s_event_count++;
            currentDataPoint.valueheater = dataPointPtr->valueheater;
            App_SendCommand(currentDataPoint.valueheater ? CMD_HUMI_ON : CMD_HUMI_OFF);
            break;

        case EVENT_Motor:
            s_event_count++;
            currentDataPoint.valueMotor = dataPointPtr->valueMotor;
            App_SendCommand(currentDataPoint.valueMotor ? CMD_MOTOR_ON : CMD_MOTOR_OFF);
            break;

        case EVENT_Buzzer:
            s_event_count++;
            currentDataPoint.valueBuzzer = dataPointPtr->valueBuzzer;
            App_SendCommand(currentDataPoint.valueBuzzer ? CMD_BUZZER_ON : CMD_BUZZER_OFF);
            break;

        case WIFI_SOFTAP:
        case WIFI_AIRLINK:
        case WIFI_STATION:
        case WIFI_CON_ROUTER:
        case WIFI_DISCON_ROUTER:
        case WIFI_CON_M2M:
        case WIFI_DISCON_M2M:
            break;

        case WIFI_RSSI:
            (void)wifiData->rssi;
            break;

        case TRANSPARENT_DATA:
            break;

        case WIFI_NTP:
            (void)ptime;
            break;

        case MODULE_INFO:
            (void)ptModuleInfo;
            break;

        default:
            break;
        }
    }

    return 0;
}

/**
* @brief 数据点采集：把本地传感器/执行器状态写入数据点
*/
void userHandle(void)
{
    if (App_DhtIsValid())
    {
        currentDataPoint.valuetemp = App_GetTemp();
        currentDataPoint.valuehumi = App_GetHumi();
    }
    currentDataPoint.valueheater = Actuator_GetHumidifier() ? 1 : 0;
    currentDataPoint.valueMotor = Actuator_GetMotor() ? 1 : 0;
    currentDataPoint.valueBuzzer = Actuator_GetBuzzer() ? 1 : 0;
    if (ADC_Sensor_IsValid())
    {
        currentDataPoint.valueair_quality = ADC_Sensor_GetAir();
        currentDataPoint.valuelight_intensity = ADC_Sensor_GetLight();
    }
}

void userFilterValidDataPoints(dataPointFlags_t *flags)
{
    if (!App_DhtIsValid())
    {
        flags->flagtemp = 0;
        flags->flaghumi = 0;
    }
    if (!ADC_Sensor_IsValid())
    {
        flags->flagair_quality = 0;
        flags->flaglight_intensity = 0;
    }
}

/**
* @brief 数据点初始化
*/
void userInit(void)
{
    memset((uint8_t *)&currentDataPoint, 0, sizeof(dataPoint_t));
}

uint32_t gizGetTimerCount(void)
{
    return g_ms;
}

/**
* @brief MCU 复位（云端下发重启命令时调用）
*/
void mcuRestart(void)
{
    __set_FAULTMASK(1);
    NVIC_SystemReset();
}

uint32_t gizGetEventCount(void)
{
    return s_event_count;
}

/**
* @brief 串口写：MCU -> ESP32(GAgent)
* @note  帧内 0xFF 后必须补 0x55，这是机智云串口协议要求
*/
int32_t uartWrite(uint8_t *buf, uint32_t len)
{
    uint8_t escaped[2 * sizeof(protocolDeviceInfo_t)];
    uint16_t wireLen = 0;
    uint32_t i;

    if (buf == NULL || len == 0 || len > sizeof(protocolDeviceInfo_t))
    {
        return -1;
    }

    for (i = 0; i < len; i++)
    {
        escaped[wireLen++] = buf[i];
        if (i >= 2 && buf[i] == 0xFF && (i + 1) < len)
        {
            escaped[wireLen++] = 0x55;
        }
    }

    if (!Comm_EspWrite(escaped, wireLen))
    {
        return -1;
    }
    return (int32_t)len;
}
