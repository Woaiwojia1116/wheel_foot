#include "module_mgr.h"
#include "main.h"
#include <string.h>

static void module_mgr_task(void *pvParameters);

/* 管理任务参数：优先级/栈大小/基准周期可按需调整 */
#define MODULE_MGR_TASK_PRIO     20
#define MODULE_MGR_STACK_SIZE    512      /* 单位：字。printf 浮点格式化吃栈，勿太小 */
#define MODULE_MGR_TICK_MS       1        /* 慢tick派发基准周期 */

/* 注册表：按 init_order 升序的单向链表（同序按注册先后，稳定） */
static module_t *s_head  = NULL;
static uint8_t   s_count = 0;
static TaskHandle_t s_mgr_task = NULL;

/* ---------- 临界区辅助 ----------
 * 调度器启动前 taskENTER_CRITICAL 不可用：port.c 里 uxCriticalNesting
 * 初值为 0xaaaaaaaa，退出临界区时计数到不了 0，中断不会被重新打开，
 * TIM7(HAL tick) 会被永久屏蔽，首个 HAL_Delay 即卡死（uwTick 冻结）。
 * 因此启动前退化为直接开关全局中断——此阶段无任务，唯一并发者是
 * 中断，且没有中断会访问模块链表，屏蔽只是保险。 */
static inline void mod_cs_enter(void)
{
    if (xTaskGetSchedulerState() == taskSCHEDULER_NOT_STARTED) {
        __disable_irq();
    } else {
        taskENTER_CRITICAL();
    }
}

static inline void mod_cs_exit(void)
{
    if (xTaskGetSchedulerState() == taskSCHEDULER_NOT_STARTED) {
        __enable_irq();
    } else {
        taskEXIT_CRITICAL();
    }
}

/* ========================== 管理器生命周期 ========================== */

void module_mgr_init(void)
{
    s_head  = NULL;
    s_count = 0;
}

void module_mgr_start(void)
{
    if (s_mgr_task != NULL) {
        return;                     /* 已启动 */
    }
    BaseType_t ok = xTaskCreate((TaskFunction_t)module_mgr_task,
                                (const char *)"mod_mgr",
                                (uint16_t)MODULE_MGR_STACK_SIZE,
                                (void *)NULL,
                                (UBaseType_t)MODULE_MGR_TASK_PRIO,
                                (TaskHandle_t *)&s_mgr_task);
    if (ok != pdPASS) {
        printf("module_mgr: task create failed!\r\n");
        s_mgr_task = NULL;
    }
}

/* ========================== 增删 API ========================== */

int module_register(module_t *m)
{
    if (m == NULL || m->name == NULL) {
        return -1;
    }

    /* 防重复注册：按指针查链表 */
    mod_cs_enter();
    for (module_t *p = s_head; p != NULL; p = p->_next) {
        if (p == m) {
            mod_cs_exit();
            printf("module_mgr: '%s' already registered\r\n", m->name);
            return -1;
        }
    }

    /* 升序插入：插在第一个 init_order 严格更大的节点之前 */
    module_t **link = &s_head;
    while (*link != NULL && (*link)->init_order <= m->init_order) {
        link = &(*link)->_next;
    }
    m->_next        = *link;
    *link           = m;
    m->state        = MODULE_REGISTERED;
    m->_last_tick   = 0;
    s_count++;
    mod_cs_exit();

    return 0;
}

int module_unregister(module_t *m)
{
    if (m == NULL) {
        return -1;
    }

    mod_cs_enter();
    module_t **link = &s_head;
    while (*link != NULL && *link != m) {
        link = &(*link)->_next;
    }
    if (*link == NULL) {
        mod_cs_exit();
        return -1;                  /* 不在链表中 */
    }
    *link        = m->_next;
    m->_next     = NULL;
    module_state_t was = m->state;
    m->state    = MODULE_IDLE;
    s_count--;
    mod_cs_exit();
    /* 摘链后再 deinit：此刻 fast/slow 派发都不可能再进入本模块 */

    if (was == MODULE_READY && m->deinit != NULL) {
        m->deinit(m);
    }
    return 0;
}

int module_init(module_t *m)
{
    if (m == NULL || m->state != MODULE_REGISTERED) {
        return -1;
    }
    if (m->init != NULL && m->init(m) != 0) {
        m->state = MODULE_ERROR;
        printf("module_mgr: '%s' init FAILED\r\n", m->name);
        return -1;
    }
    m->state      = MODULE_READY;
    m->_last_tick = HAL_GetTick();
    printf("module_mgr: '%s' ready\r\n", m->name);
    return 0;
}

int module_deinit(module_t *m)
{
    if (m == NULL || m->state != MODULE_READY) {
        return -1;
    }
    if (m->deinit != NULL) {
        m->deinit(m);
    }
    m->state = MODULE_REGISTERED;
    printf("module_mgr: '%s' deinit\r\n", m->name);
    return 0;
}

void module_init_all(void)
{
    /* 链表已按 init_order 升序维护，直接顺序初始化 */
    for (module_t *m = s_head; m != NULL; m = m->_next) {
        if (m->state == MODULE_REGISTERED) {
            module_init(m);
        }
    }
}

/* ========================== 派发 ========================== */

/* TIM2 1ms 中断上下文。链表修改都在 taskENTER_CRITICAL 内进行，
 * 而 TIM2 优先级 == configMAX_SYSCALL_INTERRUPT_PRIORITY(5)，临界区
 * 会屏蔽本中断，因此 ISR 看到的链表永远是完整一致的状态。 */
void module_fast_tick(void)
{
    for (module_t *m = s_head; m != NULL; m = m->_next) {
        if (m->state == MODULE_READY && m->fast_tick != NULL) {
            m->fast_tick(m);
        }
    }
}

/* ========================== 管理任务 ========================== */

static void module_mgr_task(void *pvParameters)
{
    (void)pvParameters;
    TickType_t xLastWakeTime = xTaskGetTickCount();

    while (1) {
        vTaskDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(MODULE_MGR_TICK_MS));

        uint32_t now = HAL_GetTick();
        for (module_t *m = s_head; m != NULL; m = m->_next) {
            if (m->state != MODULE_READY || m->slow_tick == NULL ||
                m->tick_period_ms == 0) {
                continue;
            }
            /* 无符号减法天然处理 HAL_GetTick 回绕 */
            if ((uint32_t)(now - m->_last_tick) >= m->tick_period_ms) {
                m->_last_tick = now;
                m->slow_tick(m);
            }
        }
    }
}

/* ========================== 查询 ========================== */

module_t* module_find(const char *name)
{
    if (name == NULL) {
        return NULL;
    }
    for (module_t *m = s_head; m != NULL; m = m->_next) {
        if (strcmp(m->name, name) == 0) {
            return m;
        }
    }
    return NULL;
}

uint8_t module_count(void)
{
    return s_count;
}
