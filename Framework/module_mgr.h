#ifndef __MODULE_MGR_H
#define __MODULE_MGR_H

#include <stdint.h>
/* 注意：本头文件不包含 main.h，避免与 main.h 的聚合包含形成循环；
 * 需要 HAL/FreeRTOS 的使用方（module_mgr.c 等）自行在包含本头文件
 * 之后再包含 main.h。 */

/* ============================================================
 * 动态增删初始化框架（模块管理器）
 *
 * 每个功能单元（传感器/执行器/软件功能）用一份 module_t 描述符
 * 自描述生命周期，注册进管理器链表后统一初始化与调度：
 *   - fast_tick : TIM2 1ms 中断上下文，硬实时工作（如 FOC 控制环）
 *   - slow_tick : 管理任务上下文，软实时周期工作（如姿态解算、遥测）
 *
 * 使用范式（开机批量）：
 *   module_mgr_init();
 *   module_register(&mod_xxx);      // 只登记，不初始化
 *   module_init_all();              // 按 init_order 升序逐个 init
 *
 * 使用范式（运行时动态增删，任意任务上下文）：
 *   module_register(&mod_xxx);      // 登记
 *   module_init(&mod_xxx);          // 初始化，成功后 tick 开始被派发
 *   module_deinit(&mod_xxx);        // 反初始化，tick 停止派发，可再 init
 *   module_unregister(&mod_xxx);    // 摘链（若在运行会先自动 deinit）
 *
 * 约束：
 *   1. module_t 必须为静态/全局存储，禁止栈上注册（链表持有其指针）。
 *   2. 注册/注销/反初始化请在任务上下文调用，不要在中断里调用。
 *   3. 模块间初始化依赖用 init_order 表达：被依赖者 order 更小。
 * ============================================================ */

typedef enum {
    MODULE_IDLE       = 0,   /* 未注册（静态零初始化即此态） */
    MODULE_REGISTERED = 1,   /* 已注册，未初始化 */
    MODULE_READY      = 2,   /* init 成功，tick 会被派发 */
    MODULE_ERROR      = 3,   /* init 失败 */
} module_state_t;

typedef struct module_s module_t;
struct module_s {
    const char *name;
    uint8_t     init_order;                /* 越小越先初始化 */
    int       (*init)(module_t *self);     /* 可为 NULL；返回 0 视为成功 */
    void      (*deinit)(module_t *self);   /* 可为 NULL；应幂等 */
    void      (*fast_tick)(module_t *self);/* 1ms 中断上下文，可为 NULL */
    void      (*slow_tick)(module_t *self);/* 任务上下文，可为 NULL */
    uint16_t    tick_period_ms;            /* slow_tick 周期，0 表示不调度 */
    /* ---- 以下由管理器维护，注册前须清零（static 零初始化即可） ---- */
    module_state_t state;
    uint32_t    _last_tick;
    module_t   *_next;
};

/* 管理器生命周期 */
void      module_mgr_init(void);
void      module_mgr_start(void);          /* 创建 1ms 基准的慢tick管理任务 */

/* 动态增删 API（任务上下文） */
int       module_register(module_t *m);    /* 0=成功，-1=非法/重复注册 */
int       module_unregister(module_t *m);  /* 运行中会自动先 deinit */
int       module_init(module_t *m);        /* 0=成功；失败置 MODULE_ERROR */
int       module_deinit(module_t *m);      /* 幂等；成功后可再 init */
void      module_init_all(void);           /* 按 init_order 升序初始化所有 REGISTERED 模块 */

/* 派发接口 */
void      module_fast_tick(void);          /* 仅在 TIM2 1ms 回调中调用 */

/* 查询 */
module_t* module_find(const char *name);
uint8_t   module_count(void);

#endif /* __MODULE_MGR_H */
