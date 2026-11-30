#ifndef __LQR_CTRL_H
#define __LQR_CTRL_H

#include "main.h"
#define LQR_T  5//LQR控制的周期
#define PID_OR_LQR 1 //是不是使用：LQRL
#define THETA_LIMIT 10 //角度先富

/* 本周期 LQR 控制量，供遥测读取 */
float lqr_get_u(void);

//先使用传统PID调
typedef struct 
{
    float Kp;
    float Ki;
    float Kd;
    float integral;
}PID_;
extern module_t mod_lqr;
#endif
