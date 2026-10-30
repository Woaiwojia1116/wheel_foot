# 模块管理器使用指南

> 对应代码：`Framework/module_mgr.h` / `Framework/module_mgr.c`
> 本指南面向日常开发：怎么理解这套模式、怎么用、怎么加新模块、哪些坑不要踩。

---

## 1. 这套模式解决什么问题

**以前**：每个功能（MPU6050、编码器、FOC 电机、舵机……）的初始化散落在 `main.c`，周期性工作有的在 TIM2 中断里硬编码（`velocityOpenloop(10)`），有的要手动建 FreeRTOS 任务。想临时停用某个功能只能注释代码重新编译。

**现在**：每个功能写成一个**模块**——一份 `module_t` 描述符，说明自己"怎么初始化、怎么反初始化、周期性做什么活"。`main.c` 只负责把它们注册进来，剩下的统一交给框架：

| 你想做的事 | 以前 | 现在 |
|---|---|---|
| 上电初始化某功能 | main.c 里手写调用 | 注册后 `module_init_all()` 自动按序完成 |
| 周期性干活 | 建任务 或 写进中断 | 填 `slow_tick`（任务级）或 `fast_tick`（中断级） |
| 临时停用 | 注释 + 重编译 | `module_deinit(&mod_xxx)` 一行 |
| 恢复 | 取消注释 + 重编译 | `module_init(&mod_xxx)` 一行 |

---

## 2. 心智模型

### 2.1 模块 = 描述符 + 生命周期

```c
module_t mod_xxx = {
    .name           = "xxx",        /* 名字，用于日志和 module_find */
    .init_order     = 0,            /* 越小越先初始化（表达依赖） */
    .init           = xxx_mod_init, /* 初始化回调，返回 0 = 成功；可为 NULL */
    .deinit         = xxx_mod_deinit,/* 反初始化回调，须幂等；可为 NULL */
    .fast_tick      = NULL,         /* 1ms 中断上下文周期回调；可为 NULL */
    .slow_tick      = xxx_mod_slow_tick, /* 任务上下文周期回调；可为 NULL */
    .tick_period_ms = 10,           /* slow_tick 周期 */
};
```

### 2.2 状态机

```
                    register              init
   MODULE_IDLE  ───────────▶  MODULE_REGISTERED ───────▶  MODULE_READY
 （未注册）                   （已登记，未初始化）   │        （tick 会被派发）
        ▲                          ▲    ▲               │ init 失败
        │        unregister        │    │ deinit        ▼
        └──────────────────────────┘    └──────────  MODULE_ERROR
```

只有 **MODULE_READY** 状态的模块，它的 `fast_tick` / `slow_tick` 才会被派发。

### 2.3 两级 tick 怎么选

| | fast_tick | slow_tick |
|---|---|---|
| 运行上下文 | TIM2 1ms **中断** | 管理任务（1ms 基准轮询） |
| 适合 | 硬实时控制（FOC 闭环） | 姿态解算、遥测打印、舵机控制 |
| 耗时预算 | **必须短**（软件 I2C 读一次 ≈ 0.5ms 已接近上限，读两次会饿死调度器） | 几 ms 可以接受，但别死等 |
| 现有使用者 | mod_bldc_foc | mod_mpu6050(10ms)、mod_telemetry(100ms) |

---

## 3. 工程现状：已接入的模块

`main.c` 的 `USER CODE 2` 区现在是唯一的装配点：

```c
module_mgr_init();
module_register(&mod_as5600);     /* order 0  ：编码器            */
module_register(&mod_mpu6050);    /* order 0  ：IMU + 10ms 姿态解算 */
module_register(&mod_sts3032);    /* order 0  ：舵机 DMA 接收      */
module_register(&mod_bldc_foc);   /* order 10 ：电机（含 3s 标定）*/
module_register(&mod_telemetry);  /* order 20 ：100ms 遥测打印    */
module_init_all();                /* 按 order 从小到大依次 init   */

module_mgr_start();               /* 创建慢tick管理任务           */
HAL_TIM_Base_Start_IT(&htim2);    /* 最后启动快tick中断           */
vTaskStartScheduler();
```

模块描述符本身住在各驱动文件里：`User_app/FOC.c`（mod_bldc_foc）、`User_driver/MagneticSensor.c`（mod_as5600）、`User_driver/mpu6050.c`（mod_mpu6050）、`User_driver/sts3032.c`（mod_sts3032）、`User_app/telemetry.c`（mod_telemetry）。

上电时串口会逐个打印 `module_mgr: 'xxx' ready`，失败的模块打印 `init FAILED`——这是排查问题的第一手信息。

---

## 4. 日常操作

### 4.1 临时停用 / 恢复（运行时，任意任务里调用）

```c
#include "module_mgr.h"   /* main.h 已聚合，通常无需显式包含 */

module_deinit(&mod_bldc_foc);   /* 电机零矢量停转 + 关 PWM，tick 不再派发 */
module_init(&mod_bldc_foc);     /* 重新标定并恢复运转 */
```

### 4.2 彻底摘除（ unregister = 摘链 + 自动 deinit ）

```c
module_unregister(&mod_mpu6050);  /* 若在运行会先自动 deinit，再从链表摘除 */
```

注销后想用回来：`module_register(&mod_mpu6050); module_init(&mod_mpu6050);`

### 4.3 动态挂载一个新模块（先注册后初始化）

```c
module_register(&mod_xxx);   /* 只登记，不会自动初始化 */
module_init(&mod_xxx);       /* 显式初始化，成功后 tick 开始派发 */
```

注意：**register 不会自动 init**。开机路径之所以"只 register 不 init"，是因为 `module_init_all()` 会统一做；运行时动态挂载则需要你自己跟上 `module_init`。

### 4.4 改 FOC 目标速度

```c
bldc_set_target(5.0f);   /* rad/s。原硬编码 velocityOpenloop(10) 的目标值已成变量 */
```

### 4.5 改某个模块的慢tick频率

直接改描述符里的数字（如 `mpu6050.c` 里 `mod_mpu6050` 的 `.tick_period_ms = 10` → `5`）。
运行时也可以直接改字段：`mod_mpu6050.tick_period_ms = 5;`（uint16_t 单字节对齐写，无并发风险）。

提频前先看 `User_driver/mpu6050.c` 里 `mod_mpu6050` 注释中的提频路径（软件 I2C 耗时限制）。

---

## 5. 新增一个模块（三步）

以"舵机周期摆动控制"为例（对应将来把注释掉的 ServoControl_Task 转成模块）：

**第 1 步：在驱动文件里写回调 + 描述符**（如 `User_driver/sts3032.c`）

```c
static void servo_ctrl_slow_tick(module_t *self)
{
    (void)self;
    /* 周期性活：读姿态、算目标、Servo_ControlPosition(...) */
}

module_t mod_servo_ctrl = {
    .name           = "servo_ctrl",
    .init_order     = 15,              /* 依赖 sts3032(order 0) 先 init */
    .init           = NULL,            /* 没有额外初始化就填 NULL */
    .deinit         = NULL,
    .fast_tick      = NULL,
    .slow_tick      = servo_ctrl_slow_tick,
    .tick_period_ms = 20,
};
```

**第 2 步：在对应头文件里声明**（如 `sts3032.h`）

```c
extern module_t mod_servo_ctrl;
```

**第 3 步：在 `main.c` 注册**

```c
module_register(&mod_servo_ctrl);
```

如果新建了 .c 文件，记得在 `CMakeLists.txt` 的 `target_sources` 里登记。
`fast_tick` 模块同理，只是把周期活写进 `fast_tick` 字段（且必须满足耗时预算）。

---

## 5.1 实战：新增 LQR 平衡控制模块

LQR 是最好的完整案例，因为它涉及本框架最重要的决策：**用 slow_tick，还是自己建任务？**

### 第 0 步：决策——选哪种执行形态

| | 形态 A：slow_tick | 形态 B：独立任务 |
|---|---|---|
| 控制周期 | ≥5ms（受共享执行流约束） | 严格 1~2ms（任务内 `vTaskDelayUntil` 自管节拍） |
| 节拍抖动 | 会被同任务的其他慢tick顺延（如 printf 卡 3~4ms） | 只受更高优先级任务/中断影响 |
| 资源开销 | 0 | 独占栈（约 1KB）+ TCB |
| 适合 | 调参初期、对抖动不敏感的慢速控制 | 平衡控制（抖动直接引发车体抖振） |

**决策规则**：控制周期 ≥5ms 且能容忍 ±1ms 抖动 → A；要 1ms 严格周期或对抖动敏感 → B。
原工程被注释的 `LQRControl_Task` 就是 `vTaskDelay(1)` 的 1ms 任务，平衡场景**建议直接选 B**。
两种模板都给全，选一种即可，将来 A 升 B 只改模块文件内部。

### 第 1 步：把状态量从上游模块导出（两种形态都需要）

LQR 需要 IMU 姿态和轮子状态，但它们目前是上游模块**函数内的 static 局部变量**，先导出成文件级变量 + 读取函数。

`User_driver/mpu6050.c`：

```c
/* 文件级姿态输出（供 LQR 等控制模块读取）。
 * 32 位对齐 float 在 CM4 上单次读写是原子的，跨上下文读无需加锁 */
static float s_att_angle = 0.0f;    /* 互补滤波后的倾角 */
static float s_att_rate  = 0.0f;    /* 角速度 */

float mpu6050_get_angle(void) { return s_att_angle; }
float mpu6050_get_rate(void)  { return s_att_rate;  }
```

在 `mpu6050_mod_slow_tick()` 末尾把滤波结果写入这两个变量；`mpu6050.h` 里补两个函数声明。
`User_driver/FOC.c` 同理：把 `velocityOpenloop()` 里滤波后的 `Sensor_Velocity * ENC_DIR`
存入文件级 `s_wheel_speed`，提供 `float bldc_get_speed(void)`。

平衡控制还需要 IMU 比 10ms 更快：把 `mod_mpu6050` 的 `.tick_period_ms` 改成 5
（软件 I2C 一次读取约 1ms、约占 20% CPU，安全；更快的路径见该文件注释里的提频四步）。

### 第 2 步：模块代码（形态 B：独立任务，推荐用于平衡）

新建 `User_app/lqr_ctrl.c`（+ `.h` 声明 `extern module_t mod_lqr;`）：

```c
#include "lqr_ctrl.h"

/* LQR 增益，按你的状态向量定义整定后填入 */
static const float K[4] = {-18.7f, -2.1f, -0.9f, -1.5f};

static TaskHandle_t s_lqr_task = NULL;

static void lqr_task(void *arg)
{
    (void)arg;
    TickType_t last = xTaskGetTickCount();
    while (1) {
        vTaskDelayUntil(&last, pdMS_TO_TICKS(1));    /* 严格 1ms 控制周期 */

        float u = 0.0f;
        /* 例：u = -(K0*倾角 + K1*角速度 + K2*位移 + K3*轮速) */
        u -= K[0] * mpu6050_get_angle();
        u -= K[1] * mpu6050_get_rate();
        /* state[2] 位移、state[3] 轮速按你的状态定义补全 */
        bldc_set_target(u);                          /* 输出给电机模块 */
    }
}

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
    bldc_set_target(0);             /* 安全兜底：停 LQR 必须同时清电机目标 */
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
```

优先级 25 的含义：高于 mod_mgr(20)，LQR 随时抢占遥测/姿态等慢tick；低于中断，
FOC 的 1ms 快tick（TIM2 中断）永远最优先。栈 256 字按实际用量调
（`uxTaskGetStackHighWaterMark()` 检查）。

### 第 2' 步：形态 A 模板——slow_tick（调参初期够用）

同一个文件里，去掉任务和 init 建任务的逻辑，换成：

```c
static void lqr_slow_tick(module_t *self)
{
    (void)self;
    /* 同样的 LQR 计算；无 while、无 delay，5ms 被调一次 */
}

module_t mod_lqr = {
    .name           = "lqr",
    .init_order     = 15,
    .init           = NULL,           /* 没有额外初始化 */
    .deinit         = lqr_mod_deinit, /* 兜底清目标仍然要 */
    .fast_tick      = NULL,
    .slow_tick      = lqr_slow_tick,
    .tick_period_ms = 5,
};
```

### 第 3 步：注册 + 联动规则

`CMakeLists.txt` 登记源文件，然后 main.c：

```c
module_register(&mod_lqr);    /* 放在 mod_bldc_foc 之后、mod_telemetry 之前 */
```

**联动规则（重要）**：运行时停电机要先停 LQR 再停电机，顺序反了 LQR 会在下一个周期
把目标又写回去：

```c
module_deinit(&mod_lqr);        /* 先：删任务/停计算 + 目标清零 */
module_deinit(&mod_bldc_foc);   /* 后：电机零矢量停转 */
```

想更稳，在 LQR 周期计算开头加一道状态闸门：

```c
module_t *foc = module_find("bldc_foc");
if (foc == NULL || foc->state != MODULE_READY) return;   /* 电机不在位就不输出 */
```

这套联动也是现成的调试工作流：`module_deinit(&mod_lqr)` + `bldc_set_target(2.0f)`
= 手动推转模式；`module_init(&mod_lqr)` = 切回平衡模式。全程不重启、不重编译。

---

## 6. 规则与禁忌

1. **`module_t` 必须是静态或全局变量**。链表长期持有它的指针，栈上变量函数返回后就悬空了。
2. **增删 API 只能在任务上下文调用**（普通函数、任务里都行），不要在中断回调里 register/unregister/init/deinit。中断里唯一合法的是框架替你调的 `module_fast_tick()`。
3. **依赖用 `init_order` 表达**：被依赖的模块 order 要更小。当前约定：编码器/IMU/舵机 = 0，FOC = 10（依赖编码器），新控制类模块 > 10，遥测 = 20。
4. **slow_tick 里不要长时间阻塞**。所有慢tick共享管理任务一个执行流，一个模块卡 50ms，其他模块的节拍全被拖后。典型反例：`printf` 浮点一行 ≈ 3~4ms（阻塞发送），所以 telemetry 刻意设在 100ms。
5. **fast_tick 预算更严**：总预算 1ms，当前 FOC 环里一次软件 I2C 读编码器 ≈ 0.5ms。往 fast_tick 里加代码前先估耗时；绝对不要在中断里读两次软件 I2C（`FOC.c` 顶部注释记录过这个事故：调度器会停摆）。
6. **deinit 要幂等**：重复 deinit / deinit 未初始化的模块，框架会直接拒绝（返回 -1），但回调内部也别做不可重复的操作。
7. **init 里的阻塞要想清楚**：`mod_bldc_foc` 的 init 含 3 秒零电角标定，放在开机路径（调度器启动前）没问题；若运行时动态 init 它，会卡住调用它的任务 3 秒。
8. **调度器启动前不要用 `taskENTER_CRITICAL()`**：开机路径（`module_init_all()` 之前）FreeRTOS 的临界区嵌套计数尚未初始化，退出时中断不会被重新打开，TIM7（HAL tick）被永久屏蔽，第一个 `HAL_Delay` 就会卡死（症状：`uwTick` 冻结）。框架内部已用"感知调度器状态"的 `mod_cs_enter/exit` 规避；你自己写的模块 init 如果需要保护，请仿照 `module_mgr.c` 里的辅助函数，或干脆不在 init 里用临界区（启动前无任务并发）。
9. **printf 与舵机共用 USART1**：遥测打印和舵机收发会互相污染（历史遗留，本期未改）。遥测已限 100ms 低频；后续要做舵机高频控制时，先把 printf 换成 DMA 发送或独立串口。

---

## 7. 常见问题排查

| 现象 | 先查什么 |
|---|---|
| 电机上电不转 | 串口有没有 `module_mgr: 'bldc_foc' ready`？没有 → init 失败（看 FAILED 日志）或忘了 register |
| 某模块的 tick 没在跑 | 它的状态是不是 READY？（deinit 后是 REGISTERED，tick 停发是**正常行为**）`tick_period_ms` 是不是 0 / 慢tick回调是不是 NULL |
| 调度器停摆 / 卡死 | fast_tick 里是不是塞了耗时操作（软件 I2C 读多次、printf）？ |
| 慢tick节拍抖动大 | 是不是有别的 slow_tick 在阻塞（printf）？管理任务栈够不够（printf 吃栈，当前 512 字） |
| 编译报 `unknown type name 'module_t'` | 包含顺序：先 `module_mgr.h` 再用它的头文件（`main.h` 已聚合在 FOC.h 之前，正常写法不会遇到） |

---

## 8. API 速查

```c
/* 生命周期（任务上下文调用） */
void      module_mgr_init(void);         /* 清空注册表（main 里调用一次）   */
void      module_mgr_start(void);        /* 创建 1ms 慢tick管理任务          */
int       module_register(module_t *m);  /* 登记；0 成功 / -1 非法或重复     */
int       module_unregister(module_t *m);/* 摘链（运行中自动先 deinit）      */
int       module_init(module_t *m);      /* 初始化；0 成功 / -1 失败         */
int       module_deinit(module_t *m);    /* 反初始化，可再 init              */
void      module_init_all(void);         /* 按 init_order 升序初始化全部     */

/* 派发（框架内部调用，勿手动调） */
void      module_fast_tick(void);        /* TIM2 1ms 回调里派发快tick        */

/* 查询 */
module_t* module_find(const char *name); /* 按名字找模块                     */
uint8_t   module_count(void);            /* 当前注册数                       */
```

---

## 9. 硬件验收清单（重构后首次上板）

1. 上电 → 串口依次打印 5 个模块 `ready` → 电机开始转（默认目标 10 rad/s）
2. 每 100ms 一行 `[tel] target=10.00 rad/s, angle=...`
3. 注释掉 main.c 里任意一条 `module_register` 重编译 → 对应功能消失，其余正常
4. 调试器或测试任务里执行 `module_deinit(&mod_bldc_foc)` → 电机停转、系统不卡；`module_init(&mod_bldc_foc)` → 重新标定后恢复运转
