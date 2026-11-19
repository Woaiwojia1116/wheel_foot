#include "main.h"

// static inline float median3(float a, float b, float c)
// {
//     if ((a >= b && a <= c) || (a >= c && a <= b)) return a;
//     if ((b >= a && b <= c) || (b >= c && b <= a)) return b;
//     return c;
// }
// float MedianFilter3(float data)
// {
//     static float buf[3] = {0};
//     static uint8_t idx = 0;
//     static uint8_t inited = 0;

//     // 首拍用实测值填满缓冲，避免从 0 起步
//     if (!inited) {
//         buf[0] = buf[1] = buf[2] = data;
//         inited = 1;
//     }

//     buf[idx] = data;
//     idx = (idx + 1) % 3;

//     return median3(buf[0], buf[1], buf[2]);
// }
float Tf = 0.15;


/* ========================== 实例化低通 ========================== */
void LowPassFilter_Init(LowPassFilter_t *f, float Tf_s)
{
    if (f == NULL) return;
    f->state   = 0.0f;
    f->prev_us = 0;
    f->Tf      = Tf_s;
}

/* 一阶低通：alpha 随实际 dt 计算，采样周期波动时截止频率仍然恒定 */
float LowPassFilter_Update(LowPassFilter_t *f, float data)
{
    if (f == NULL) return data;

    unsigned long now_us = micros();

    if (f->prev_us == 0) {
        f->state   = data;      /* 首拍直接用实测值填满 */
        f->prev_us = now_us;
        return data;
    }

    float dt = (now_us - f->prev_us) * 1e-6f;
    f->prev_us = now_us;

    float alpha = f->Tf / (f->Tf + dt);
    data = alpha * f->state + (1.0f - alpha) * data;

    f->state = data;
    return data;
}

float LowPssFilter(float data)
{
    static float temp = 0;
    unsigned long now_us = micros();
    static uint32_t prve_us = 0;
    if(prve_us==0)
    {
        temp = data;
        prve_us = now_us;
        return data;
    }
    float dt = (now_us - prve_us)*1e-6f;

    float alpha = Tf/(Tf + dt);
    data = alpha*temp + (1.0f-alpha)*data;

    
    
    temp = data;
    prve_us = now_us;
    return data;
}
