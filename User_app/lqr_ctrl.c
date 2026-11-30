#include "lqr_ctrl.h"

static const float K[4] = {0.3732f, 0.0292f, 0.0185f, 0.06681f};

/* 本周期控制量快照：10ms 任务写，telemetry 任务读 */
static volatile float s_lqr_u = 0.0f;

static TaskHandle_t s_lqr_task = NULL;


#ifdef PID_OR_LQR
    PID_ Speed_PID = {
        .Kp = 0.33,
        .Ki = 0.012,
        .integral = 0,
    };
    PID_ Angle_PID = {
        .Kp = 0.4,
        .Kd = 0.007,
    };
#endif

static void lqr_task(void *arg)
{
    (void)arg;
    TickType_t last = xTaskGetTickCount();
    while (1) {
        vTaskDelayUntil(&last, pdMS_TO_TICKS(LQR_T));    /* 严格 5ms 控制周期 */


#ifdef PID_OR_LQR
    float angle = mpu6050_get_angle();      /* 倾角 deg */
    float rate  = mpu6050_get_rate();       /* 角速度 deg/s */


    /* 目标轮速先固定 0（原地平衡）；接遥控时把 0.0f 换成给定 */
    float v    = 0.5f * (Motor_GetSpeed(&motor_left)
                            + Motor_GetSpeed(&motor_right));
    float verr = v - 0.0f;

    if (Speed_PID.Ki != 0.0f) {
        Speed_PID.integral += verr * LQR_T;
    }

    float theta = Speed_PID.Kp * verr + Speed_PID.Ki * Speed_PID.integral;
    if (theta > THETA_LIMIT) {
        theta = THETA_LIMIT;
        if (verr > 0.0f) Speed_PID.integral -= verr * LQR_T;
    } else if (theta < -THETA_LIMIT) {
        theta = -THETA_LIMIT;
        if (verr < 0.0f) Speed_PID.integral -= verr * LQR_T;
    }
    float theta_ref = theta;

    /* ---------- 内环：角度 PD，5ms 一次 ---------- */
    float uq = -(Angle_PID.Kp * (angle - theta_ref) + Angle_PID.Kd * rate);

#elif 

    float u = 0.0f;

    /* 例：u = -(K0*倾角 + K1*角速度 + K2*位移 + K3*轮速)，
        *     位移/轮速由 Motor_GetDisplacement / Motor_GetVelocity 提供 */
    // u = -(K[0] * mpu6050_get_angle() + 
    //             K[1] * mpu6050_get_rate() + K[2] * Motor_GetDisplacement(&motor_left) + K[3] * Motor_GetVelocity(&motor_left));
    u = -(K[0] * mpu6050_get_angle() + 
                K[1] * mpu6050_get_rate());
    s_lqr_u = u;
#endif



        Motor_SetTarget(&motor_left, uq*0.5);
        Motor_SetTarget(&motor_right, uq*0.5);
    }
}

/* 供遥测读取本周期控制量 */
float lqr_get_u(void) {return s_lqr_u;} 

static int lqr_mod_init(module_t *self)
{
    (void)self;
    /* 调度器启动前建任务是合法的：任务在 vTaskStartScheduler() 后才开始跑 */
    if (xTaskCreate(lqr_task, "lqr", 256, NULL, 25, &s_lqr_task) != pdPASS) {
        s_lqr_task = NULL;
        return -1;      /* 返回非 0 → 框架置 MODULE_ERROR 并打日志 */
    }
    return 0;
}

static void lqr_mod_deinit(module_t *self)
{
    (void)self;
    if (s_lqr_task != NULL) {
        vTaskDelete(s_lqr_task);    /* 从其他上下文删任务，安全 */
        s_lqr_task = NULL;
    }
    s_lqr_u = 0.0f;
    /* 安全兜底：停 LQR 必须同时清电机目标 */
    Motor_SetTarget(&motor_left, 0);
    Motor_SetTarget(&motor_right, 0);
}

module_t mod_lqr = {
    .name           = "lqr",
    .init_order     = 15,     /* 必须晚于 bldc_foc(10)：init 时电机已就绪 */
    .init           = lqr_mod_init,
    .deinit         = lqr_mod_deinit,
    .fast_tick      = NULL,
    .slow_tick      = NULL,   /* 周期由任务自己管 */
    .tick_period_ms = 0,
};