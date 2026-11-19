#include "telemetry.h"

/* ========================== 模块描述符 ========================== */
static int telemetry_mod_init(module_t *self)
{
    (void)self;
    /* 表头只打一次，方便直接导入 Excel/上位机 */
    return 0;
}

static void telemetry_slow_tick(module_t *self)
{
    (void)self;
    /* 各模块通过 getter 提供快照，本文件只负责拼一行 CSV；
     * 双电机时左右轮各一组列 */
    // printf("%lu,%.2f,%.2f,%.3f,%.3f,%.3f,%.3f,%.3f\r\n",
    //        (unsigned long)HAL_GetTick(),
    //        mpu6050_get_angle(),
    //        mpu6050_get_rate(),
    //        Motor_GetSpeed(&motor_left),
    //        Motor_GetSpeed(&motor_right),
    //        Motor_GetErr(&motor_left),
    //        Motor_GetU(&motor_left),
    //        lqr_get_u());
    // printf("%f\r\n",lqr_get_u());
    
        // printf("%f\r\n", mpu6050_get_angle());
    // printf("%f,%f\n",Motor_GetSpeed(&motor_left),Motor_GetSpeed(&motor_right));
}

module_t mod_telemetry = {

    .name           = "telemetry",
    .init_order     = 20,
    .init           = telemetry_mod_init,
    .deinit         = NULL,
    .fast_tick      = NULL,
    .slow_tick      = telemetry_slow_tick,
    .tick_period_ms = 100,
};
