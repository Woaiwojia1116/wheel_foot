#include "myfreertos.h"
#include "main.h"
/* 说明：原 mpu6050Read_task（10ms 姿态解算）已迁入 mod_mpu6050 的
 * 10ms 慢tick（User_driver/mpu6050.c），由模块管理任务统一调度。
 * Task_Init 随之取消，模块注册见 main.c。
 * 以下 Servo/LQR 任务骨架保留，后续可转成模块描述符接入框架。 */

// void ServoControl_Task(void)
// {
//     //暂时先不写
//      while(1)
        // {

        // }
// }
// void LQRControl_Task(void)
// {
//     while(1)
//     {
//         printf("123\r\n");
//         vTaskDelay(1);
//     }

// }
