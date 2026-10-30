#include "PID.h"

/* 限幅辅助函数：把 v 限制在 [lo,hi] 内 */
static float _PID_Constrain(float v, float lo, float hi)
{
    if (v > hi) return hi;
    if (v < lo) return lo;
    return v;
}

/*
    @brief 注册PID参数并清空历史状态
    @param max/min 输出限幅，同时作为积分限幅（抗积分饱和）
*/
void PID_Register(PID_typedef * PID_handle,float P,float I,float D,float max,float min)
{
    PID_handle->p = P;
    PID_handle->i = I;
    PID_handle->d = D;
    PID_handle->max = max;
    PID_handle->min = min;

    PID_handle->error = 0;
    PID_handle->error_sum = 0;
    PID_handle->error_prev = 0;
    PID_handle->out = 0;
    PID_handle->actual = 0;
    PID_handle->target = 0;
}

/* 清空积分与历史误差 */
void PID_Reset(PID_typedef * PID_handle)
{
    PID_handle->error = 0;
    PID_handle->error_sum = 0;
    PID_handle->error_prev = 0;
    PID_handle->out = 0;
}

/*
    @brief 位置式PID计算
    @note 误差定义为 target - actual（正误差表示还没达到目标）
*/
void PID_Control(PID_typedef * PID_handle)
{
    PID_handle->error_prev = PID_handle->error;
    PID_handle->error = PID_handle->target - PID_handle->actual;
    PID_handle->error_sum += PID_handle->error;



    PID_handle->out = PID_handle->p * PID_handle->error
                    + PID_handle->i * PID_handle->error_sum
                    + PID_handle->d * (PID_handle->error - PID_handle->error_prev);

    /* 输出限幅 */
    PID_handle->out = _PID_Constrain(PID_handle->out, PID_handle->min, PID_handle->max);
}
