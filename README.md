# EnvSense-IoT 多参数环境监测与远程控制终端

基于 STM32F103C8T6 的环境监测终端，已完成实板联调。按键、ASR-PRO 离线语音和机智云 App 均可控制电机。

## 功能与硬件

- OLED 中文显示温湿度、相对亮度、MQ-2 烟雾相对读数和 5 V 母线估算电流。
- ESP-01S 通过 USART2 对接机智云，上报四项环境数据，接收电机和加湿器控制指令。ASR-PRO 使用 USART3。
- PB7 控制电机，PB6 控制加湿器。温度和烟雾同时超限并持续达到设定时间后，蜂鸣器报警。
- Release 构建占用 Flash 20,656 B，RAM 链接分配 3,848 B。

## 构建与资料

1. 将 [CubeIDE 工程](code/EnvSense-IoT/) 导入 STM32CubeIDE。
2. 在 Gizwits/Inc 下将 gizwits_secrets.local.example.h 复制为 gizwits_secrets.local.h，填写自己的 PRODUCT_KEY 和 PRODUCT_SECRET。机智云产品的数据点需与协议定义一致。
3. 选择 Debug 或 Release 构建，通过 SWD 下载。ESP-01S 需配置匹配的 GAgent 固件。

[立创 EDA 工程](01_设计与工程/) · [Gerber 与 BOM](02_生产与物料/) · [天问语音工程](twen/EnvSense-Voice-4M.hd)

软件基于教学工程复刻与二次开发。代码资料、硬件资料及[设计决策记录](docs/01-设计决策记录.md)保留早期版本供参考。详见[第三方来源与版权说明](THIRD_PARTY_NOTICES.md)。
