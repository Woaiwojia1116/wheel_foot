#ifndef PID_H
#define PID_H

#include "main.h"

typedef struct
{
    float p;
    float i;
    float d;
    float actual;       /* 反馈量（当前值） */
    float target;       /* 目标值 */
    float max;          /* 输出上限 */
    float min;          /* 输出下限 */
    float error;        /* 本次误差 */
    float error_sum;    /* 误差累积（积分项） */
    float error_prev;   /* 上次误差（微分项） */
    float out;          /* 控制器输出 */
}PID_typedef;

/* 注册/初始化一个PID实例，清零历史状态 */
void PID_Register(PID_typedef * PID_handle,float P,float I,float D,float max,float min);
/* 位置式PID计算，结果写入 PID_handle->out（已限幅） */
void PID_Control(PID_typedef * PID_handle);
/* 清空积分与历史误差（换目标或停止后调用） */
void PID_Reset(PID_typedef * PID_handle);

#endif
