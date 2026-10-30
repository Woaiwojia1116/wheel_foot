#ifndef MAGNETICSENSOR_H
#define MAGNETICSENSOR_H

#include "main.h"
#include "module_mgr.h"
#define M1_AS5600    1
/******************************************************************************/
extern long  cpr;
extern float full_rotation_offset;
extern long  angle_data_prev;
extern unsigned long velocity_calc_timestamp;
extern float angle_prev;
/******************************************************************************/
void MagneticSensor_Init(void);
float getAngle(void);
float getVelocity(float angle_c);
/******************************************************************************/
/* 硬件 I2C1 路径（PB8/PB9）：与上面软件 I2C 路径独立，状态不共享。
 * 依赖 MX_I2C1_Init() 先行；init 返回 -1 表示设备不应答。 */
int            MagneticSensor_HI2C_Init(void);
unsigned short HI2C_getRawCount(void);
float          HI2C_getAngle(void);
float          HI2C_getVelocity(float angle_c);
/******************************************************************************/
/* 编码器模块：无周期工作，仅生命周期（角度读取由 FOC 控制环共用） */
extern module_t mod_as5600;

#endif
