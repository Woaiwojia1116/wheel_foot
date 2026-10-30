#ifndef __TELEMETRY_H
#define __TELEMETRY_H

#include "main.h"
#include "module_mgr.h"

/* 遥测模块：100ms 慢tick，输出一行 CSV：
 *   t_ms,imu_angle,imu_rate,foc_speed,foc_err,foc_u,lqr_u
 * 数值由各模块 getter 拉取（FOC.h / mpu6050.h / lqr_ctrl.h），
 * 打印只发生在管理任务，不进 1ms 中断。
 * 100ms 是保守取值：printf 阻塞发送一行约 4~5ms，低频避免拖累
 * mpu6050 的 20ms 慢tick；后续提速需改为 DMA 发送或独立串口。 */
extern module_t mod_telemetry;

#endif /* __TELEMETRY_H */
