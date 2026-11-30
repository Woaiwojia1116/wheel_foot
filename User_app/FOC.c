#include "FOC.h"
#include <math.h>
#include "tim.h"
#include "MagneticSensor.h"

#define ZERO_ANGLE_CAL_V      3.0f     /* 标定施加的 q 轴电压 V */
#define ZERO_ANGLE_CAL_DELAY  3000     /* 转子对齐时间 ms */

/* ========================== 电机实例 ========================== */
/* 左轮：软件 I2C 读 AS5600（PB6/PB7），TIM1 三相 PWM（PE9/PE11/PE13）
 * 右轮：硬件 I2C1 读 AS5600（PB8/PB9，400kHz），TIM3 三相 PWM（PA6/PA7/PB0）
 *
 * 两轮机械镜像安装时，编码器正方向与电角度方向必然不同，只改对应
 * 实例的 enc_dir / foc_dir 即可，控制逻辑与其它参数不用动 */

Motor_t motor_left = {
    .name       = "motor_left",
    .htim       = &htim1,
    .pwm_ch     = { TIM_CHANNEL_1, TIM_CHANNEL_2, TIM_CHANNEL_3 },
    .enc        = { getAngle, getVelocity },      /* 软件 I2C 通道 */
    .enc_dir    = 1,
    .foc_dir    = 1,
    .pole_pairs = 7,
    .wheel_r_mm = 11.0f,
    .vbus       = 12.0f,
    .u_limit    = 6.0f,
    .dt         = 0.002f,                          /* TIM2: 84MHz/84/2000 = 500Hz */
    .kp         = 3.5f,
    .ki         = 1.0f,
    .kd         = 0.9f,
    .speed_lpf  = { .state = 0.0f, .prev_us = 0, .Tf = 0.17f },
    .enabled    = 1,
};

Motor_t motor_right = {
    .name       = "motor_right",
    .htim       = &htim3,
    .pwm_ch     = { TIM_CHANNEL_1, TIM_CHANNEL_2, TIM_CHANNEL_3 },
    .enc        = { HI2C_getAngle, HI2C_getVelocity }, /* 硬件 I2C1 通道 */
    .enc_dir    = -1,
    .foc_dir    = -1,
    .pole_pairs = 7,
    .wheel_r_mm = 11.0f,
    .vbus       = 12.0f,
    .u_limit    = 6.0f,
    .dt         = 0.002f,

    .kp         = 3.5f,
    .ki         = 1.0f,
    .kd         = 0.9f,
    .speed_lpf  = { .state = 0.0f, .prev_us = 0, .Tf = 0.17f },
    .enabled    = 1,
};

/* ========================== 逆变输出 ========================== */
/* 输出三相占空比：入参为相对母线中点的相电压 */
static void setPwm(Motor_t *m, float Ua, float Ub, float Uc)
{
    /* 不同定时器的 ARR 可以不同，按实际周期换算比较值 */
    const float period = (float)(m->htim->Init.Period + 1);

    float dc_a = _constrain(Ua / m->vbus, 0.0f, 1.0f);
    float dc_b = _constrain(Ub / m->vbus, 0.0f, 1.0f);
    float dc_c = _constrain(Uc / m->vbus, 0.0f, 1.0f);

    __HAL_TIM_SetCompare(m->htim, m->pwm_ch[0], dc_a * period);
    __HAL_TIM_SetCompare(m->htim, m->pwm_ch[1], dc_b * period);
    __HAL_TIM_SetCompare(m->htim, m->pwm_ch[2], dc_c * period);
}

/* 电角度 = 机械角度 × 极对数 × 方向 - 零电角 */
static float _electricalAngle(const Motor_t *m, float mech_angle)
{   
    return _normalizeAngle((float)(m->foc_dir * m->pole_pairs) * mech_angle
                           - m->zero_electric_angle);
}

/* Park 逆变换 + Clark 逆变换，叠加中点偏移（SVPWM 马鞍波） */
static void setPhaseVoltage(Motor_t *m, float Uq, float Ud, float angle_el)
{
    (void)Ud;                    /* 当前只做 q 轴电压控制，d 轴保留 */

    angle_el = _normalizeAngle(angle_el);

    float Ualpha = -Uq * sin(angle_el);
    float Ubeta  =  Uq * cos(angle_el);

    float Ua = Ualpha;
    float Ub = (sqrt(3) * Ubeta - Ualpha) / 2;
    float Uc = (-Ualpha - sqrt(3) * Ubeta) / 2;

    float Umax = fmaxf(Ua, fmaxf(Ub, Uc));
    float Umin = fminf(Ua, fminf(Ub, Uc));

    float Uoffect = -(Umax + Umin) / 2.0f;
    float vbus_half = m->vbus / 2.0f;

    setPwm(m,
           Ua + Uoffect + vbus_half,
           Ub + Uoffect + vbus_half,
           Uc + Uoffect + vbus_half);

    // printf("%f,%f,%f\r\n",(Ua + Uoffect + vbus_half),(Ub + Uoffect + vbus_half),Uc + Uoffect + vbus_half);
}

/* ========================== 生命周期 ========================== */
void Motor_Calibrate(Motor_t *m)
{
    if (m == NULL) return;

    /* 标定期间速度环不得插手；支持运行时重新标定（任务上下文调用） */
    uint8_t was_ready = m->ready;
    m->ready = 0;

    /* 固定电角度施加电压，把转子拉到已知位置（阻塞，仅开机路径可接受） */
    setPhaseVoltage(m, ZERO_ANGLE_CAL_V, 0, _3PI_2);
    delay_ms(ZERO_ANGLE_CAL_DELAY);

    /* 此刻 zero 仍未知，直接按 zero=0 计算；重复标定不会叠加误差 */
    float mech = m->enc.get_angle();
    m->zero_electric_angle =
        _normalizeAngle((float)(m->foc_dir * m->pole_pairs) * mech);

    setPhaseVoltage(m, 0, 0, _3PI_2);

    /* 标定期间转子被强制拖动，历史控制状态全部失效 */
    m->integral     = 0.0f;
    m->last_err     = 0.0f;
    m->last_dir     = 0;
    m->angle_valid  = 0;
    m->speed_lpf.state   = 0.0f;
    m->speed_lpf.prev_us = 0;

    m->ready = was_ready;

    printf("%s: zero_elec=%.4f\r\n", m->name, m->zero_electric_angle);
}

void Motor_Init(Motor_t *m)
{
    if (m == NULL || m->htim == NULL || m->enc.get_angle == NULL || !m->enabled) {
        return;
    }

    HAL_TIM_PWM_Start(m->htim, m->pwm_ch[0]);
    HAL_TIM_PWM_Start(m->htim, m->pwm_ch[1]);
    HAL_TIM_PWM_Start(m->htim, m->pwm_ch[2]);

    Motor_Calibrate(m);

    m->ready = 1;
}

void Motor_Deinit(Motor_t *m)
{
    if (m == NULL) return;

    /* 零矢量（三相 50% 占空比）释放转矩，再关 PWM 输出 */
    setPhaseVoltage(m, 0, 0, 0);
    HAL_TIM_PWM_Stop(m->htim, m->pwm_ch[0]);
    HAL_TIM_PWM_Stop(m->htim, m->pwm_ch[1]);
    HAL_TIM_PWM_Stop(m->htim, m->pwm_ch[2]);

    m->ready = 0;
}

/* ========================== 速度环 ========================== */
void Motor_SetTarget(Motor_t *m, float rad_s)
{
    if (m == NULL) return;
    m->target = rad_s;
}

/*
    @brief 速度闭环，控制周期 = m->dt（TIM2 中断里逐个电机调用）
    @param 目标速度为 rad/s，正方向由 enc_dir/foc_dir 统一到"轮子前进"
*/

void Motor_ControlTick(Motor_t *m)
{
    if (m == NULL || !m->enabled || !m->ready) return;

    float u_cmd = 0;
    /* 整个控制周期只读一次编码器：速度和电角度共用同一读数。
       软件 I2C 一次约 0.5ms，读两遍会吞掉整个控制周期，
       饿死 SysTick/TIM7(优先级15) 导致调度器停摆 */
    float shaft_angle = m->enc.get_angle();
    float vel = m->enc.get_velocity(shaft_angle);
    vel = LowPassFilter_Update(&m->speed_lpf, vel);


    u_cmd = m->target;
    // float err = m->target - (float)m->enc_dir * vel;

    /* 换向（目标方向翻转）瞬间清空积分：旧方向的积分残留会继续"推着"
     * 原方向，是反向迟滞的主因；清零后由 P 项立即给出反向出力。
     * 用非零方向比较，目标途中经过 0 也不丢判。 */
    // int8_t dir = (int8_t)((m->target > 0.0f) - (m->target < 0.0f));
    // if (dir != 0) {
    //     if (m->last_dir != 0 && dir != m->last_dir) {
    //         m->integral = 0.0f;
    //     }
    //     m->last_dir = dir;
    // }


    // float u = m->kp * err + m->ki * m->integral
    //         + m->kd * (err - m->last_err);

    /* 输出已饱和且误差仍指向饱和方向时停止积分，抑制积分饱和 */
    // float sat = m->u_limit - 0.1f;
    // if (!((u > sat && err > 0.0f) || (u < -sat && err < 0.0f))) {
    //     m->integral += err;
    // }

    /* 位移：角度×半径逐拍累加 弧度单位*/
    // m->displacement += m->enc_dir * ((shaft_angle - m->last_angle));

    /* 单拍差分速度：不依赖滤波，调试时与滤波值对照 */
    if (!m->angle_valid) {
        m->angle_valid = 1;
        m->tel_vel = 0.0f;
    } else {
        m->tel_vel = (float)m->enc_dir
                   * (shaft_angle - m->last_angle) / m->dt;
    }

    m->last_angle = shaft_angle;

    u_cmd = _constrain(u_cmd, -m->u_limit, m->u_limit);
    setPhaseVoltage(m, u_cmd, 0, _electricalAngle(m, shaft_angle));

    /* 遥测快照：只用本轮已有的计算结果，不增加 I2C 开销 */
    // m->tel_err   = err;
    m->tel_speed = (float)m->enc_dir * vel;
    m->tel_u     = u_cmd;

    // m->last_err = err;
}

/* ========================== 遥测 getter ========================== */
float Motor_GetTarget(const Motor_t *m)     { return (m != NULL) ? m->target : 0.0f; }
float Motor_GetSpeed(const Motor_t *m)      { return (m != NULL) ? m->tel_speed : 0.0f; }
float Motor_GetErr(const Motor_t *m)        { return (m != NULL) ? m->tel_err : 0.0f; }
float Motor_GetU(const Motor_t *m)          { return (m != NULL) ? m->tel_u : 0.0f; }
float Motor_GetVelocity(const Motor_t *m)   { return (m != NULL) ? m->tel_vel : 0.0f; }
float Motor_GetDisplacement(const Motor_t *m)
{
    return (m != NULL) ? (m->displacement * 0.001f) : 0.0f;   /* mm → m */
}

/* ========================== 模块描述符 ========================== */
/* 电机列表：新增电机只需定义实例并把指针加进来 */
static Motor_t *const s_motors[] = {
    &motor_left,
    &motor_right,
};
#define MOTOR_COUNT  (sizeof(s_motors) / sizeof(s_motors[0]))

static int bldc_mod_init(module_t *self)
{
    (void)self;
    for (size_t i = 0; i < MOTOR_COUNT; i++) {
        /* 每个使能的电机都会阻塞标定约 3s，只在调度器启动前执行 */
        Motor_Init(s_motors[i]);
    }
    return 0;
}

static void bldc_mod_deinit(module_t *self)
{
    (void)self;
    for (size_t i = 0; i < MOTOR_COUNT; i++) {
        Motor_Deinit(s_motors[i]);
    }
}

/* TIM2 中断：两个电机串行跑速度环。
 * 负载估算：软件 I2C 读 AS5600 ≈ 0.5ms + 硬件 I2C1 400kHz 轮询 ≈ 0.12ms，
 * 合计约 0.65ms / 2ms 周期。后续再扩电机或提高控制频率前，
 * 应先把编码器读取改为 DMA/异步，避免 ISR 挤占调度器。 */
static void bldc_mod_fast_tick(module_t *self)
{
    (void)self;
    for (size_t i = 0; i < MOTOR_COUNT; i++) {
        Motor_ControlTick(s_motors[i]);
    }
}

module_t mod_bldc_foc = {
    .name           = "bldc_foc",
    .init_order     = 10,     /* 依赖编码器（order 0）先初始化 */
    .init           = bldc_mod_init,
    .deinit         = bldc_mod_deinit,
    .fast_tick      = bldc_mod_fast_tick,
    .slow_tick      = NULL,
    .tick_period_ms = 0,
};
