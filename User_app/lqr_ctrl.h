#ifndef __LQR_CTRL_H
#define __LQR_CTRL_H

#include "main.h"

/* 本周期 LQR 控制量，供遥测读取 */
float lqr_get_u(void);

extern module_t mod_lqr;
#endif
