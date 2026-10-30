#ifndef __STS3032_H
#define __STS3032_H

#include "main.h"
#include "usart.h"
#include "module_mgr.h"
extern DMA_HandleTypeDef hdma_usart2_rx;
#define ID_one 0x01
#define ID_two 0x02
void Servo_autoCalibrate(uint8_t ID);
void Servo_init(uint8_t ID);
void Servo_ControlPosition(uint8_t ID,uint16_t Position);
void Servo_ReceivePosition(uint8_t ID1);
uint16_t* Servo_ReadPosition(void);

/* 舵机模块：init 启动 DMA 空闲中断接收 + 自动校准，deinit 停止接收 */
extern module_t mod_sts3032;
#endif
