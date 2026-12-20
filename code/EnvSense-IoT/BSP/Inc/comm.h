#ifndef __COMM_H__
#define __COMM_H__

#include <stdint.h>

/* 语音/云端共用的单字节命令集 */
#define CMD_MOTOR_ON     0x01
#define CMD_MOTOR_OFF    0x02
#define CMD_HUMI_ON      0x03
#define CMD_HUMI_OFF     0x04
#define CMD_BUZZER_ON    0x05
#define CMD_BUZZER_OFF   0x06

void Comm_Init(void);

/* 将完整帧复制进发送队列，容纳不下时返回 0。 */
uint8_t Comm_EspWrite(const uint8_t *data, uint16_t length);
uint8_t Comm_EspTxBusy(void);
/* -1 表示接收中断或溢出导致数据不连续，0 表示无数据。 */
int8_t Comm_EspRead(uint8_t *byte);
uint8_t Comm_VoiceRead(uint8_t *byte, uint32_t *arrival_ms);

/* 调试用：累计从 ESP 收到的字节数。 */
uint32_t Comm_EspRxCount(void);

#endif
