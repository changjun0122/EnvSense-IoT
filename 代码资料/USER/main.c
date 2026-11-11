#include "stm32f10x.h"
#include "led.h"
#include "serial.h"
#include "delay.h"
#include "oled.h"
#include "usart2.h"
#include "gizwits_product.h"
#include "gizwits_protocol.h"
#include "timer.h"
#include "dht11.h"
#include "AD.h"

/*********************************************本项目各驱动代码来源于@B站 江协科技，@B站 辰哥单片机设计**********************************************/

/*********************************************本项目开源！！禁止赚黑心钱！！——B站，点亮E只大马猴**************************************************/
/*
部分功能还可以继续扩展，比如说按键控制加湿器，风扇等等
以及抛弃机智云的过度封装，使用MQTT协议，这样项目含金量也可以得到提升
总的来说，本项目既适合小白拿来练手，又有很大的提升空间
*/
/*********************************************本项目开源！！禁止赚黑心钱！！——B站，点亮E只大马猴**************************************************/
u8 temp;
u8 humi;
u8 DHT_Buffer[5];
uint8_t RxData;			         //定义用于接收串口数据的变量
uint8_t Serial_RxData;		//定义串口接收的数据变量
uint8_t Serial_RxFlag;		//定义串口接收的标志位变量
int main(void)
{ 
    DHT_Buffer[0]=71;
    DHT_Buffer[3]=0;
	DHT_Buffer[2]=14;
    DHT_Buffer[3]=37;
    SystemInit();//配置系统时钟为72M	
	delay_init(72);
	LED_Init();
	Serial_Init();//串口初始化
	USART2_Config();//串口初始化
    AD_Init();
	TIM3_Int_Init(1000-1,72-1);		//定时1ms中断   为机智云提供心跳
	OLED_Init();
	delay_ms(1000);
    OLED_ShowString(1,1,"Light:");
    OLED_ShowString(2,1,"Air_Quality:");     
    OLED_ShowString(1, 9, "%");
    OLED_ShowString(2, 15, "%");
    OLED_ShowString(3,1,"Humi");
    OLED_ShowString(3,8,"Temp");
    OLED_ShowString(3,14,".");
	userInit();
	gizwitsInit();
	delay_ms(500);
	gizwitsSetMode(WIFI_AIRLINK_MODE);
    while (1)
    {
        
	if(DHT_Get_Temp_Humi_Data(DHT_Buffer))
        {        
            OLED_ShowNum(3,5,DHT_Buffer[0],2);		
            OLED_ShowNum(3,12,DHT_Buffer[2],2);
            OLED_ShowNum(3,15,DHT_Buffer[3],2);								
        }             
        
    OLED_ShowNum(1,7,100-Get_Light_Percentage_value(),2);
    OLED_ShowNum(2,13,100-Get_MQ135_Percentage_value(),2);
    userHandle();    
    gizwitsHandle((dataPoint_t *)&currentDataPoint);
		
  }
}
/*-----------------------------------------------------------------------串口中断服务函数--------------------------------------------------------------------------*/
void USART1_IRQHandler(void)
{
	if (USART_GetITStatus(USART1, USART_IT_RXNE) == SET)		//判断是否是USART1的接收事件触发的中断
	{
		Serial_RxData = USART_ReceiveData(USART1);				//读取数据寄存器，存放在接收的数据变量
		Serial_RxFlag = 1;										    //置接收标志位变量为1
        
        /*清除USART1的RXNE标志位 读取数据寄存器会自动清除此标志位 如果已经读取了数据寄存器，也可以不执行此代码*/  
		USART_ClearITPendingBit(USART1, USART_IT_RXNE);			
  	    RxData = Serial_GetRxData();		                        //获取串口接收的数据
        if(RxData==0x03)                                           //能判断10进制的,和16进制的
        {
            LED_On();
        }
        if(RxData==0x04)
        {
            LED_Off();
        }
        if(RxData==0x05)
        {
            GPIO_SetBits(GPIOB, GPIO_Pin_7);  
        }
        if(RxData==0x06)
        {
            GPIO_ResetBits(GPIOB, GPIO_Pin_7);  
        }
        if(RxData==0x07)
        {
            GPIO_SetBits(GPIOB, GPIO_Pin_6);  
        }
        if(RxData==0x08)
        {
            GPIO_ResetBits(GPIOB, GPIO_Pin_6);  
        }
	}
}
