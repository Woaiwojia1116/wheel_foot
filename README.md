# wheel\_foot

> 面向轮足机器人底盘的 STM32F4 控制固件：**双轮 FOC 速度闭环 + LQR 平衡控制 + 模块化调度框架**。纯 C（C11）、裸机 HAL 与 FreeRTOS 混合调度、CMake + arm-none-eabi-gcc 构建，全部依赖随仓库内联，可离线复刻。

## 1. 项目定位与当前进度

**当前里程碑（2026-11）**：**双轮 FOC 速度闭环已跑通**，正在做 **LQR 平衡闭环整定**。

已经跑通的部分：

- 左右轮各接一颗 AS5600，上电分别完成零电角标定（每轮约 3 s，两轮串行共约 6 s）。
- TIM2 以 **2 ms / 500 Hz** 触发，中断里串行跑两台电机的速度环；两轮共用同一套 `Motor_ControlTick()`，控制逻辑零复制。
- 左右轮机械镜像造成的方向差异由各电机实例的 `enc_dir` / `foc_dir` 吸收（当前左轮 `+1/+1`，右轮 `-1/-1`），控制层不再区分正负号。
- LQR 任务以 **5 ms** 周期把同一个目标速度同时下发给两轮；速度环本身已能稳定跟踪阶跃目标。

正在做 / 尚未完成的部分：

- 平衡环目前只用 **[倾角, 角速度]** 两个状态，`K[2]`（位移）、`K[3]`（轮速）已经给出但未接入。
- 没有电流环，只有 q 轴电压指令；没有跌倒检测、过流/堵转保护、上电"解锁"流程。
- 遥测 `printf` 目前全部被注释，平衡调试前需要手动打开一条输出。
- 舵机仍是一次性总线自测代码，尚未做关节闭环。

> 一句话总结：**速度内环可用，平衡外环还在整定；当前代码的首要任务是先把姿态符号、轮子方向、速度环带宽这三件事钉死，再谈 K 矩阵。**

## 2. 硬件平台与资源映射

**MCU**：STM32F407VETx（Cortex-M4F，168 MHz，512 KB Flash / 192 KB SRAM，其中 64 KB CCM），CubeMX 工程 `wheel_foot.ioc`。

| 功能 | 外设 / 引脚 | 配置 |
| - | - | - |
| 左轮三相 PWM | TIM1：PE9 / PE11 / PE13 | ARR=4200，APB2 定时器时钟 168 MHz，载波 ≈40 kHz |
| 右轮三相 PWM | TIM3：PA6 / PA7 / PB0 | ARR=4200，APB1 定时器时钟 84 MHz，载波 ≈20 kHz |
| 左轮编码器 | AS5600，软件 I2C：PB6(SCL) / PB7(SDA) | 12 bit / 4096 CPR，半周期 2 µs ≈250 kHz |
| 右轮编码器 | AS5600，硬件 I2C1：PB8(SCL) / PB9(SDA) | Fast Mode 400 kHz，轮询读取 |
| IMU | MPU6050，软件 I2C：PB10(SCL) / PB11(SDA) | ±2000 dps（16.4 LSB/°/s），**5 ms 慢 tick（200 Hz）** |
| 调试串口 | USART1 | 115200 8N1，`printf` 重定向到此 |
| 舵机总线 | USART2 | 115200 8N1，DMA1_Stream5 + Idle 中断已配置；当前接收启动被注释 |
| 控制节拍 | TIM2 | PSC=84-1，ARR=2000-1，**2 ms / 500 Hz**，NVIC 抢占优先级 5 |
| HAL 时基 | TIM7 | 1 ms `HAL_IncTick()`，优先级 15（与 RTOS tick 解耦） |

> ⚠️ `User_driver/mpu6050.c` 顶部注释写的是 PB4/PB5，属于历史遗留；**实际引脚以 [IIC.h](file:///home/MC/Embed/wheel_foot/BSP/IIC.h) 中的 PB10/PB11 为准**。改线或查问题时不要被这行注释带偏。

## 3. 技术栈与工具链

| 项目 | 选型 |
| - | - |
| 语言 / 标准 | C11（`-std=gnu11`，`CMAKE_C_EXTENSIONS ON`） |
| HAL | STM32Cube FW\_F4 **V1.28.3**（随仓库内联） |
| RTOS | FreeRTOS kernel **V11.1.0**，heap\_4，`configTOTAL_HEAP_SIZE = 26 KB` |
| RTOS 配置 | `configTICK_RATE_HZ = 1000`，`configMAX_PRIORITIES = 32`，`configPRIO_BITS = 3` |
| 构建 | CMake ≥ 3.22 + Ninja，`CMakePresets.json`（Debug / Release） |
| 编译器 | `arm-none-eabi-gcc`（需在 PATH 中），`-mcpu=cortex-m4 -mfpu=fpv4-sp-d16 -mfloat-abi=hard` |
| 优化 | Debug `-O0 -g3`；Release `-Os -g0` |
| 链接 | `STM32F407XX_FLASH.ld`，`--specs=nano.specs` + `-u _printf_float` + `--gc-sections` |
| 调试/烧录 | OpenOCD（`openocd.cfg`）+ `arm-none-eabi-gdb`，或 VSCode `cppdbg` + Cortex-Debug 任务 |
| 代码生成 | STM32CubeMX（TargetToolchain = CMake） |

### 构建与烧录

```bash
# 配置 + 编译
cmake --preset Debug
cmake --build build/Debug

# 产物：build/Debug/wheel_foot.elf 与 wheel_foot.map
# 仓库当前不自动生成 .hex / .bin；需要时自行：
arm-none-eabi-objcopy -O ihex   build/Debug/wheel_foot.elf build/Debug/wheel_foot.hex
arm-none-eabi-objcopy -O binary build/Debug/wheel_foot.elf build/Debug/wheel_foot.bin

# 终端 1：启动 OpenOCD（GDB server :3333）
openocd -f openocd.cfg

# 终端 2：GDB 下载与调试
arm-none-eabi-gdb build/Debug/wheel_foot.elf
(gdb) target remote :3333
(gdb) monitor reset halt
(gdb) load
(gdb) break main
(gdb) continue
```

VSCode 下等价操作：`Tasks: Run Task → build` 编译，`Tasks: Run Task → start-openocd` 启动 GDB server，再 `F5 (OpenOCD Debug)`。`.vscode/launch.json` 里的 `miDebuggerPath` 已配置为 Linux 路径 `/usr/bin/arm-none-eabi-gdb`；换机器时只需确认工具链路径。

**体积实测（Debug `-O0`，2026-11-19 构建）**：

```
   text     data      bss
  75404      940    30356
FLASH: 76352 B / 512 KB (14.56%)
RAM:   31296 B / 128 KB (23.88%)
```

## 4. 软件架构

### 4.1 分层视图

```
User_app/      FOC.c  lqr_ctrl.c  telemetry.c  myfreertos.c
               └─ 控制策略、整机任务编排
Framework/     module_mgr.c
               └─ 模块描述符注册表 / 状态机 / 两级 tick 派发
User_driver/   MagneticSensor.c  mpu6050.c  sts3032.c  PID.c  filter.c  foc_utils.c
               └─ 器件驱动与算法原语（无业务时序）
BSP/           IIC.c
               └─ 总线对象化的软件 I2C（多总线复用同一套时序）
Core/          main.c  tim.c  usart.c  i2c.c  dma.c  gpio.c  *_it.c
               └─ CubeMX 生成的外设初始化与中断入口
Drivers/       STM32F4xx_HAL_Driver + CMSIS（内联，不走包管理器）
freertos/      FreeRTOS V11.1.0 kernel + heap_4 + GCC port
```

### 4.2 模块管理器：把"功能"变成可插拔描述符

每个功能单元用一份 `module_t` 自描述生命周期，`main.c` 只负责登记：

```c
module_mgr_init();
module_register(&mod_as5600);     // init_order = 0
module_register(&mod_mpu6050);    // init_order = 0
module_register(&mod_sts3032);    // init_order = 0
module_register(&mod_bldc_foc);   // init_order = 10  ← 依赖编码器先就绪
module_register(&mod_telemetry);  // init_order = 20
module_register(&mod_lqr);        // init_order = 15  ← 依赖电机已就绪
module_init_all();                // 链表按 order 升序，实际顺序：
                                  // as5600/mpu6050/sts3032 → bldc_foc → lqr → telemetry
module_mgr_start();               // 创建 1 ms 基准的管理任务（prio 20）
HAL_TIM_Base_Start_IT(&htim2);    // 快 tick 最后开：ISR 首次触发时全员已就绪
vTaskStartScheduler();
```

- **两级 tick**：`fast_tick` 跑在 TIM2 中断（硬实时，仅 `mod_bldc_foc`）；`slow_tick` 跑在管理任务里按 `tick_period_ms` 轮询。

| 模块 | tick 类型 | 周期 | 运行上下文 |
| - | - | - | - |
| `mod_bldc_foc` | `fast_tick` | 2 ms | TIM2 ISR，prio 5 |
| `mod_mpu6050` | `slow_tick` | **5 ms** | 管理任务，prio 20 |
| `mod_sts3032` | `slow_tick` | 100 ms | 管理任务，prio 20 |
| `mod_telemetry` | `slow_tick` | 100 ms | 管理任务，prio 20 |
| `mod_lqr` | 自建任务 | **5 ms** | 独立任务，prio 25 |

- **状态机**：`IDLE → REGISTERED → READY`（init 失败进 `ERROR`），只有 `READY` 的模块才会被派发；支持运行时 `module_init / module_deinit / module_unregister`。
- **依赖表达**：不用回调钩子，只用 `init_order` 排序（链表按升序插入，同序保持注册先后）。
- **临界区兼容**：调度器启动前 `taskENTER_CRITICAL()` 不可用（`uxCriticalNesting` 初值异常会导致中断永久关闭、TIM7 时基冻结），框架按 `xTaskGetSchedulerState()` 自动降级为 `__disable_irq()/__enable_irq()`。

> 代码注释里多处仍写"1 ms 快 tick"，那是 TIM2 改成 2 ms 之前的历史描述；**实际周期以 `Core/Src/tim.c` 的 `PSC=84-1 / ARR=2000-1` 为准**。

详细用法与踩坑记录见 [module_mgr_guide.md](file:///home/MC/Embed/wheel_foot/Framework/module_mgr_guide.md)。

### 4.3 控制链路（当前实际代码）

```
lqr_task（独立任务，5 ms，prio 25）
   ├─ mpu6050_get_angle()   → 互补滤波后的倾角，单位「度」
   ├─ mpu6050_get_rate()    → 绕 Y 轴角速度，单位「度/秒」
   ├─ u = -(K[0]·angle + K[1]·rate)
   └─ Motor_SetTarget(&motor_left,  u * 0.5)
      Motor_SetTarget(&motor_right, u * 0.5)

TIM2 ISR（2 ms，prio 5）→ module_fast_tick() → bldc_mod_fast_tick()
   └─ for motor in {left, right}:            // 两轮串行，单次中断内跑完
        Motor_ControlTick(m)
          1. enc.get_angle()          一次 I2C 读数，角度与速度共用
          2. enc.get_velocity(angle)  实际 dt 差分 + 一阶低通（Tf = 0.17 s）
          3. err = target − enc_dir × vel
          4. 换向检测 → 清积分；输出饱和且同向 → 停积分
          5. u = kp·err + ki·∫err + kd·Δerr，限幅 ±6 V
          6. 逆 Park / 逆 Clark + 中点偏移（SVPWM 马鞍波）→ 三相占空比
```

`Motor_t` 把极对数、零电角、积分、滤波状态、PWM 句柄等收进实例，**新增电机只需再定义一个实例并加进 `s_motors[]`**；左右轮方向差异只通过 `enc_dir` / `foc_dir` 两个符号位吸收。

### 4.4 电机实例与方向约定

| | 左轮 `motor_left` | 右轮 `motor_right` |
| - | - | - |
| 三相 PWM | TIM1（PE9/PE11/PE13，40 kHz） | TIM3（PA6/PA7/PB0，20 kHz） |
| 编码器 | 软件 I2C（PB6/PB7），`getAngle/getVelocity` | 硬件 I2C1（PB8/PB9），`HI2C_getAngle/HI2C_getVelocity` |
| `enc_dir` | `+1` | `−1` |
| `foc_dir` | `+1` | `−1` |
| 极对数 | 7 | 7 |
| 轮半径 | 11 mm | 11 mm |
| 母线 / 限幅 | 12 V / ±6 V | 12 V / ±6 V |
| 速度环参数 | `kp=3.5, ki=1.0, kd=0.9` | 同左 |
| 速度低通 | `Tf = 0.17 s` | `Tf = 0.17 s` |

约定：**`target > 0` 表示轮子"前进"方向**。左右轮镜像安装时，编码器正方向与电角度方向都会反过来，所以右轮两个符号同时取 `−1`。**改接线后若一个轮子反了，必须成对翻转该轮的 `enc_dir` 与 `foc_dir`，只翻一个会把速度环变成正反馈。**

### 4.5 任务与时间基准

| 基准 / 任务 | 来源 | 周期 | 优先级 | 服务对象 |
| - | - | - | - | - |
| 控制节拍 | TIM2 | 2 ms | 5（NVIC） | FOC 速度环（两轮串行） |
| HAL 时基 | TIM7 | 1 ms | 15（NVIC） | `HAL_Delay` / `HAL_GetTick` / `micros()` |
| RTOS 滴答 | SysTick | 1 kHz | 内核 | `vTaskDelay` / 任务调度 |
| `mod_mgr` | FreeRTOS 任务 | 1 ms 基准轮询 | 20 | IMU 5 ms、舵机/遥测 100 ms |
| `lqr` | FreeRTOS 任务 | 5 ms（`vTaskDelayUntil`） | 25 | 平衡控制 |

三条硬件时基互相独立：把控制周期从 1 ms 改成 2 ms 不会影响 `HAL_Delay` 精度或 RTOS 时基。任务侧 `lqr`（25）高于 `mod_mgr`（20），所以遥测 `printf` 再慢也不会拖 LQR 的节拍；但 **IMU 的 5 ms 更新是在 prio 20 的管理任务里跑的**，LQR 读到的姿态最多可能比当前时刻旧 5 ms，相位也不固定。

## 5. 当前控制实现细节

### 5.1 FOC 速度环（已跑通）

每台电机在每个 2 ms 控制周期内执行一次：

```c
float shaft_angle = m->enc.get_angle();          // 机械角 rad（含多圈）
float vel         = m->enc.get_velocity(shaft_angle); // rad/s，实际 dt 差分
vel = LowPassFilter_Update(&m->speed_lpf, vel);  // Tf = 0.17 s

float err = m->target - m->enc_dir * vel;

float u = m->kp * err + m->ki * m->integral
        + m->kd * (err - m->last_err);

// 饱和时停积分；换向时清积分
m->integral += err * m->dt;

u = _constrain(u, -m->u_limit, m->u_limit);
setPhaseVoltage(m, u, 0, _electricalAngle(m, shaft_angle));
```

实现要点：

- **单次编码器读数**：一次 `get_angle()` 同时供速度、电角度、位移使用，避免在 ISR 里读两遍软件 I2C。
- **实际 dt 差分**：`getVelocity()` 用 `micros()` 算 `Ts`，低通也用实际 `dt` 算 `alpha`，所以采样抖动不会改变截止频率。
- **抗积分饱和**：输出接近 `u_limit` 且误差仍指向饱和方向时停止积分。
- **换向清积分**：目标方向翻转时把 `integral` 清零，避免反向迟滞。
- **标定屏蔽速度环**：`Motor_Calibrate()` 期间 `ready=0`，控制环直接返回。

参数与量纲：`target`、`tel_speed`、`tel_vel` 都是 **rad/s**（轮子角速度，不是线速度）；`u` 是 **V**（q 轴电压指令）；`vbus=12 V`；`u_limit=±6 V`。`wheel_r_mm=11` 只用于位移换算。

### 5.2 姿态解算（MPU6050）

`mod_mpu6050` 每 **5 ms** 执行一次（`slow_tick`，管理任务 prio 20）：

```c
Angle_xz   = -atan2(Accx, Accz) * 180 / PI;                 // 加速度计倾角（度）
Angle_gyro = Angle + Gyroy / 16.4f * dt;                     // 陀螺积分（度）
Angle      = 0.01f * (Angle_xz - Angle_gyro) + Angle_gyro;   // 互补滤波
```

- 输出：`mpu6050_get_angle()`（度）、`mpu6050_get_rate()`（度/秒）。
- `alpha = 0.01`、5 ms 周期 → 加速度计修正时间常数约 **0.5 s**，较慢；好处是不怕振动，坏处是上电后若车体不竖直，倾角会慢慢"漂"向真实值。
- **上电时 `Angle` 从 0 开始**，不是从加速度计实测值开始。平衡测试必须让车体在上电/标定结束时保持竖直静止，否则 LQR 一启动就会带着错误零点输出。
- MPU6050 当前配置（`MPU6050_Init()`）：`SMPLRT_DIV=9` → 内部采样率 **100 Hz**；`CONFIG=0x06` → **DLPF 5 Hz**。这个数字对平衡影响很大，见 §6。
- 没有做陀螺零偏标定；零偏靠互补滤波中的加速度计项慢慢修正。

### 5.3 LQR 平衡环（整定中）

```c
static const float K[4] = {0.3732f, 0.0292f, 0.0185f, 0.06681f};

// 当前实际启用：只用倾角 + 角速度
float u = -(K[0] * mpu6050_get_angle() +
            K[1] * mpu6050_get_rate());

Motor_SetTarget(&motor_left,  u * 0.5f);
Motor_SetTarget(&motor_right, u * 0.5f);
```

- 控制周期 5 ms，符号约定是 `u = -(K·state)`。
- **K[2]（位移）与 K[3]（轮速）尚未接入**；`K[2]`、`K[3]` 对应的 `Motor_GetDisplacement()` / `Motor_GetVelocity()` 已存在，但前者实现有误、后者噪声大（见 §6.2）。
- 输出 `u` 被当作 **轮子目标角速度 rad/s**，再乘 `0.5` 分给两轮。也就是说 `u=4` 时每轮目标 2 rad/s。
- 由于两轮目标相同，**当前没有转向/偏航控制**，也没有左右轮差速。
- `K[0]` 乘的是「度」，`K[1]` 乘的是「度/秒」，输出却是「rad/s」，量纲是混的。整定 K 时不要把角度换成弧度而不改系数，否则输出会差 57 倍。

### 5.4 遥测与舵机

- **遥测**：`mod_telemetry` 每 100 ms 进入 `telemetry_slow_tick()`，但**当前所有 `printf` 都被注释**，串口没有周期数据。调试平衡前必须先打开一条（建议先用 `printf("%.3f,%.3f,%.3f,%.3f\r\n", angle, rate, speed_l, lqr_u)` 这种短行）。
- 完整 CSV 行（`t_ms,imu_angle,imu_rate,speed_l,speed_r,err_l,u_l,lqr_u`）保留在 [telemetry.c](file:///home/MC/Embed/wheel_foot/User_app/telemetry.c) 的注释里，需要时取消注释。
- **舵机**：`mod_sts3032` 每 100 ms 调一次 `sts3032_mod_Control()`；`toggle` 使它在第一次调用时给 2 号、1 号舵机各发一次位置 2100，之后不再发送，本质是总线自测。`Servo_init()` 里的 DMA 空闲接收启动被注释，所以目前**只发不收**。
- 舵机指令走 **USART2**，`printf` 走 **USART1**，两者不共用串口；这点与早期文档描述不同。
- `Servo_DebugPrint()` 在 `HAL_UARTEx_RxEventCallback()`（中断上下文）里阻塞发送十六进制帧，一旦启用接收就会在 ISR 里占用约 1 ms，启用前应改成环形缓冲 + 任务发送。

## 6. 平衡整定路线

### 6.1 上板前的检查顺序

先不要直接调 K。按下面顺序逐项确认，任何一项反了，后面的参数都会"越调越乱"：

1. **轮子方向**：`Motor_SetTarget(&motor_left, +2.0f)` 和 `Motor_SetTarget(&motor_right, +2.0f)`，两轮都应朝车体"前进"方向转。若一正一反，检查该轮的 `enc_dir/foc_dir` 是否成对写错。
2. **编码器符号**：手推车体前进，`Motor_GetSpeed()` 两轮都应为正；`Motor_GetVelocity()`（未滤波）同号。若反了，改 `enc_dir`（同时确认 `foc_dir`）。
3. **倾角符号**：车体向前倾，`mpu6050_get_angle()` 的符号必须与你的控制定义一致。当前公式是 `-atan2(Accx, Accz)`，把车向前倾（假设 X 轴朝前）应得到一个固定符号；用 GDB 打两次数确认。
4. **角速度符号**：车体向前倾的过程中，`mpu6050_get_rate()` 的符号应与倾角变化方向一致；不一致说明陀螺轴取错（当前取 `Gyroy`）。
5. **LQR 输出方向**：车体向前倾时，`lqr_get_u()` 应驱动两轮向前"追"车体。若轮子往后跑，先把 LQR 整体取反（改 `K` 符号或改 `u` 的符号），不要靠翻转电机方向来"凑"。
6. **直立零点**：上电和 6 s 标定期间必须让车体保持竖直静止；否则 `Angle` 的 0 点不是竖直，LQR 会持续输出一个偏置。

### 6.2 接入 4 状态前必须修的实现问题

| 问题 | 位置 | 影响 | 建议 |
| - | - | - | - |
| **位移累加错误** | `Motor_ControlTick()`：`displacement += enc_dir * (int32_t)(shaft_angle * wheel_r_mm)` | 每拍累加的是"当前绝对角度×半径"，不是角度增量，数值会随时间线性膨胀，完全不能作为位移状态 | 改成先算 `d_angle = shaft_angle - last_angle`（处理跨圈），再累加 `d_angle * wheel_r_mm` |
| **微分项未除 dt** | `u = ... + kd * (err - last_err)` | `kd` 与 2 ms 控制周期强耦合，改周期必须重调 | 改为 `kd * (err - last_err) / dt` |
| **轮速状态噪声大** | `tel_vel = (angle - last_angle) / dt` | 4096 CPR 下单拍量化噪声约 ±0.77 rad/s | 用滤波后的 `Motor_GetSpeed()` 做 K[3] 反馈，或多点差分 |
| **速度低通太慢** | `speed_lpf.Tf = 0.17 s` | 内环带宽约 0.9 Hz，平衡外环没有足够权限 | 先降到 20~50 ms |
| **IMU DLPF 5 Hz** | `MPU6050_Init()` 写 `0x1A=0x06` | 姿态相位滞后几十毫秒 | 改 `0x03` 或 `0x02` |
| **无陀螺零偏标定** | `mpu6050.c` | 零偏靠加速度计慢修正，上电后短时漂移 | 上电静止采样 N 次求均值并从 `Gyroy` 扣除 |
| **上电 6 s 不动** | `bldc_mod_init()` 两轮各标定 3 s | 调试时容易误判"死机" | 串口打印标定开始/结束；或把结果存 Flash 跳过 |
| **无跌倒/过流保护** | `lqr_ctrl.c` / `FOC.c` | 倾倒或堵转时持续满压 | 加倾角阈值、电流/温度检测、堵转超时 |
| **遥测默认关闭** | `telemetry.c` | 没有数据无法整定 | 先打开一条 100 ms 短行；后续改 DMA 或二进制帧 |
| **舵机 tick 里 `vTaskDelay(2)`** | `sts3032_mod_Control()` | 首次调用阻塞管理任务 2 ms，影响同任务里的 IMU/遥测 | 去掉 delay，或把舵机拆成独立任务 |
| **ISR 内阻塞打印** | `HAL_UARTEx_RxEventCallback()` → `Servo_DebugPrint()` | 启用接收后会在中断里发十几字节（≈1 ms） | 改为环形缓冲，任务侧发送 |

## 7. 已知局限与改进方向

| 局限 | 现状 / 影响 | 建议方向 |
| - | - | - |
| **无电流环** | 只做 q 轴电压指令 `Uq`，`Ud` 占位未用；转矩随母线电压与反电动势漂移 | 增加相电流采样（INA240/ACS712 + ADC 注入组），做 Id=0 的双电流环 |
| **平衡只用了 2 状态** | `K[2]/K[3]` 未接入，没有位置/轮速反馈，无法自主"回到原点" | 先修位移累加，再用滤波轮速；补状态观测与 K 整定 |
| **无转向控制** | 两轮目标永远相同，不能差速转向 | 增加 yaw 状态或遥控差速项 |
| **软件 I2C 在 ISR 内忙等** | 左轮 AS5600 单次 ≈0.5 ms；两轮合计 ≈0.65 ms，占 2 ms 周期约 33% | 改 DMA/异步，或把左轮也迁到硬件 I2C |
| **测速量化噪声偏大** | 4096 CPR、2 ms 单点差分约 ±0.77 rad/s | 多点差分窗口 / 观测器 / 编码器插值 |
| **速度环带宽受滤波主导** | `Tf = 0.17 s`（≈0.9 Hz） | 降到 20~50 ms，再重调 `kp/kd` |
| **PID 微分项未除 `dt`** | `kd·Δerr` 与采样周期耦合 | 改为 `kd·Δerr/dt` |
| **开机会阻塞约 6 s** | 两轮各 3 s 零电角标定，PWM 已开、调度器未启动 | 标定结果存 Flash，正常启动跳过 |
| **遥测吞吐低且默认关闭** | 100 ms 一次 `printf`，当前全部注释；单行阻塞 4~5 ms | 先打开短行，再改 DMA / 独立串口 / 二进制帧 |
| **姿态链路存在可调滞后** | DLPF 5 Hz + 100 Hz 内部采样 + 5 ms 慢 tick + 0.5 s 互补滤波 | 见 §6.2 的 IMU DLPF / 零偏条目 |
| **无零偏/温漂补偿** | 陀螺零偏未标定 | 上电静止采样 + 运行时慢修正 |
| **舵机仅总线自测** | 一次发位置 2100，接收未启用 | 做协议读写封装 + 关节闭环 |
| **无保护与故障处理** | 无过流/过温/堵转检测，无编码器失效降级，`Error_Handler()` 死循环 | 加监控、降级策略、故障日志 |
| **无自动化测试 / CI** | 验证靠上板与 GDB | 抽出算法层做宿主机单元测试，CI 跑编译 + 静态分析 |

## 8. 目录结构

```
wheel_foot/
├── Core/              CubeMX 生成：main / tim / usart / i2c / dma / gpio / it / msp
├── Drivers/           STM32F4xx HAL + CMSIS（内联）
├── BSP/               板级支持：软件 I2C 总线对象（IIC.c/h）
├── Framework/         模块管理器 + 使用指南
├── User_driver/       器件驱动与算法：AS5600 / MPU6050 / STS3032 / PID / filter / foc_utils
│                      （PID.c 是通用位置式 PID，当前 FOC 用的是自己的内联实现）
├── User_app/          FOC 控制、LQR、遥测、FreeRTOS 任务骨架
├── freertos/          FreeRTOS V11.1.0（src / include / GCC port / heap_4）
├── cmake/             工具链文件（gcc-arm-none-eabi / starm-clang）+ CubeMX 生成清单
├── build/             构建输出（git 忽略）
├── CMakeLists.txt     用户侧源文件与包含路径
├── CMakePresets.json  Debug / Release 预设（Ninja）
├── STM32F407XX_FLASH.ld
├── startup_stm32f407xx.s
├── openocd.cfg        OpenOCD 调试/下载配置
└── wheel_foot.ioc     CubeMX 工程（改外设从这里重新生成）
```

## 9. 故障排查手册

排查顺序固定为四层：**时基 → 调度 → 控制环 → 算法/硬件**。跳过前两层直接猜算法，是这类固件最常见的误判来源（例如"卡死在 `delay_us`"其实是被高优先级 ISR 饿死，见 [9.3 Case A](#case-a调试器总停在-delay_us不是死循环)）。

### 9.1 五分钟分层定位

接好 GDB（`openocd -f openocd.cfg` + `target remote :3333`）后按 `Ctrl+C` 暂停，依次执行：

```
# 1) 时基是否活着（两条命令各执行两次，看数值是否变化）
p uwTick
p TIM7->CNT

# 2) 调度器是否在跳
p xTaskGetTickCount()
p uxTaskGetSchedulerState()      # 2 = taskSCHEDULER_RUNNING

# 3) 控制环是否在跑（隔 1 秒各读一次，应变化）
p motor_left.ready               # 1 = PWM 已开且零电角已标定
p motor_right.ready
p motor_left.tel_speed           # 滤波后速度 rad/s
p motor_right.tel_speed
p motor_left.tel_u               # 限幅后 q 轴电压 V
p motor_right.tel_u
p mpu6050_get_angle()
p mpu6050_get_rate()
p lqr_get_u()

# 4) 框架与内存
p module_count()                 # 当前注册 6 个
p xPortGetFreeHeapSize()         # heap_4，总量 26 KB
```

| 观察结果 | 结论 | 去向 |
| - | - | - |
| `uwTick` 与 `TIM7->CNT` 都不变 | CPU 被高优先级 ISR 占满，或全局中断被关 | 9.3 Case A |
| `uwTick` 在涨、`xTaskGetTickCount()` 不动 | RTOS tick 被屏蔽，或 SysTick 优先级高于 `configMAX_SYSCALL_INTERRUPT_PRIORITY` | 查 NVIC 优先级配置 |
| 调度正常、`tel_u` 恒为 0 | 电机未就绪 / 目标为 0 / 限幅过小 | 看 `ready`、`enabled`、`u_limit` |
| `tel_vel` 有值、`tel_speed` 恒为 0 | 低通首拍未填满，或 `micros()` 异常 | 复位后重看；确认 TIM7 未被停 |
| `lqr_get_u()` 恒为 0 | LQR 任务没跑，或角度/角速度都是 0 | 看 `uxTaskGetSchedulerState()`、`mpu6050_get_angle()` |
| 全部正常但仍不转 | 硬件层：驱动器使能、母线电压、相序 | 示波器看 TIM1/TIM3 三相占空比是否对称 |

### 9.2 症状速查表

| 症状 | 高概率原因 | 定位手段 | 处理 |
| - | - | - | - |
| 调试器反复停在 `delay_us()` / IIC 位翻转 | ISR 时长 ≥ 中断周期，CPU 饥饿（不是死循环） | 连读两次 `TIM7->CNT`；算 ISR 占空比 | 恢复 TIM2 2 ms；降 ISR 负载 |
| `uwTick` 冻结 | TIM2 长期抢占 TIM7，或临界区未退出 | `p uwTick` 两次对比 | 见 Case A |
| 停在 `Error_Handler()` | HAL 初始化失败（HSE / PLL / 外设） | `bt` 看调用栈 | 查 8 MHz 晶振与 PLLM=4 / PLLN=168 / PLLP=2 |
| 上电即 HardFault | 栈溢出、野指针、ISR 里调阻塞 API | `p SCB->CFSR`、`p SCB->HFSR`、`bt` | 加任务栈；ISR 内禁用 `printf`/`HAL_Delay` |
| `printf` 无输出 / `%f` 打印为空 | 串口未通；newlib-nano 剥离浮点格式化 | 逻辑分析仪看 TX；查链接参数 | 见 Case C |
| **串口完全没有周期数据** | **`telemetry.c` 里所有 `printf` 被注释** | 看文件当前内容 | 打开一条短行 |
| 电机完全不转 | `ready=0`（标定未跑完）、`enabled=0`、PWM 未启动 | `p motor_left.ready/enabled/tel_u` | 看串口是否打印 `zero_elec=` |
| 两轮同向目标却一正一反 | 某轮 `enc_dir` / `foc_dir` 与实际接线不符 | 手转轮子看 `tel_speed` 符号 | 成对翻转该轮两个符号 |
| 一给目标就飞车 / 等幅振荡 | `enc_dir` 或 `foc_dir` 只翻了一个，速度环变正反馈 | 手转轮子，看 `tel_speed` 符号与目标是否同向 | 检查符号位 |
| 换向迟滞，"给反向要等一下" | 积分残留 | 换向瞬间读 `tel_u` 是否仍指原方向 | 已有换向清积分；确认 `last_dir` 逻辑未被绕过 |
| 稳态低频抖动 / 嗡嗡 | 单点差分量化噪声（±0.77 rad/s）+ `kp/kd` 偏大 | 对比 `tel_vel`（未滤波）与 `tel_speed` | 降 `kp/kd`，或增大 `speed_lpf.Tf` |
| 阶跃响应 0.3~0.5 s 才到位 | `Tf = 0.17 s` 把带宽压到约 0.9 Hz | 给阶跃看 `tel_speed` 上升时间 | 把 `Tf` 降到 20~50 ms 试探 |
| 每次上电 `zero_elec` 都不同 | 标定电压不足，转子没被真正拖动 | 连续多次上电对比串口打印值 | 见 Case B |
| 编码器读数恒 `0xFFFF` / `cpr=0` | AS5600 无应答：供电、上拉、7 位地址 `0x36`、接线 | 串口告警 `I2C read failed!`；示波器看 SCL | 补 4.7 kΩ 上拉，核对 PB6/PB7 与 PB8/PB9 |
| 右轮完全不响应 | `motor_right.enabled=0`，或硬件 I2C1 无应答 | 看启动日志 `hardware I2C1 channel not found!`；`p motor_right.ready` | 查 PB8/PB9 接线与上拉；确认 `MX_I2C1_Init()` 已执行 |
| 平衡时车体向一边加速倒 | 倾角符号、LQR 符号、轮子方向三者之一相反 | 手向前倾，看 `angle` 与 `u` 符号，再看轮子转向 | 按 §6.1 顺序逐项确认 |
| 平衡时高频抖 / 越调越振 | IMU DLPF 5 Hz 的相位滞后 + LQR 增益过大 | 对比 `angle` 与真实倾角；看 `rate` 噪声 | 先改 DLPF 到 44 Hz，再降 `K[1]` |
| 上电后前几秒自己走 | `Angle` 从 0 起步，车体未竖直；或标定期间被碰 | 观察 `angle` 收敛过程 | 上电保持竖直；加"姿态收敛后再使能 LQR" |
| `module_mgr: task create failed` | FreeRTOS 堆不足（26 KB） | `p xPortGetFreeHeapSize()` | 加 `configTOTAL_HEAP_SIZE` 或减任务栈 |
| 一开遥测，姿态就变卡 | `printf` 单行阻塞 4~5 ms，挤占 `mpu6050` 的 5 ms 慢 tick | 看 `slow_tick` 节拍是否漂移 | 降频、改 DMA 发送、或换独立串口 |
| 上电后 6 s 内完全没反应 | 两轮各 3 s 零电角标定 | 串口是否有 `zero_elec=` 打印 | 正常现象；可改 Flash 缓存标定结果 |

### 9.3 典型故障

#### Case A：调试器总停在 `delay_us()`，不是死循环

- **现象**：程序像冻住，`Ctrl+C` 后反复停在 `delay_us()` 的 while 或 `IIC.c` 的位翻转上。

- **判据**：`TIM7->CNT` 仍在递增 → `delay_us()` 不可能死循环（它唯一的退出条件就是 TIM7 计数变化）。真正的原因是 TIM2 ISR 时长 ≥ 中断周期，CPU 几乎全耗在 ISR 内，调试器随机采样自然命中 ISR 里最热的那几行。

- **本项目实测**：曾把 TIM2 设成 `Period = 500-1`（0.5 ms），而当时单轮 ISR（软件 I2C 读 AS5600 ≈0.42 ms + 控制计算）≈0.47~0.5 ms，占用接近 100%；优先级 5 的 TIM2 长驻使优先级 15 的 SysTick/TIM7 被长期抢占，任务停摆、`uwTick` 停止增长。

- **现状**：TIM2 为 `PSC=84-1 / ARR=2000-1`（2 ms / 500 Hz），`Motor_t.dt = 0.002f`。**现在每 2 ms 要串行跑两轮**：左轮软件 I2C ≈0.5 ms + 右轮硬件 I2C ≈0.12 ms + 两次控制计算，合计约 0.65 ms，占周期约 33%。再扩电机或把周期改回 1 ms 前，必须先降低 ISR 负载。

- **铁律**：改 TIM2 周期必须同时改 `wheel_foot.ioc`、`Core/Src/tim.c` 与两个 `Motor_t.dt`，只改一处会在下次 CubeMX 生成时被打回。

#### Case B：零电角标定"延迟上电才正常"

- **现象**：MCU 先上电、驱动后上电时运行正常；两者同时上电就转向异常或抖动。

- **机理**：`Motor_Calibrate()` 在启动阶段施加 `ZERO_ANGLE_CAL_V = 3 V` 拉转子 3 s。若驱动未上电（或电压不足），转子实际没被拖动，`zero_electric_angle` 记录的是随机机械位置；偶尔这个随机值恰好给出正确方向的转矩，形成"假性正常"。**现在两轮串行标定，总时长约 6 s，两轮都必须在这段时间内保持供电且转子可自由转动。**

- **判据**：连续多次上电，对比串口打印的 `zero_elec=`，数值不一致即说明标定在随机位置上完成。

- **处理**：保证标定时母线已上电且电压足够（提高 `ZERO_ANGLE_CAL_V` 或延长 `ZERO_ANGLE_CAL_DELAY`），并始终用"同时上电"验证，不要用上电时序掩盖标定缺陷。

#### Case C：`printf` 没有输出 / 只有空行 / 浮点全打不出来

按顺序排除四个独立原因：

1. **当前代码里确实没打印**：`telemetry_slow_tick()` 里所有 `printf` 都被注释了。先打开一条。
2. **物理链路**：`printf` 经 `__io_putchar()` → `HAL_UART_Transmit(&huart1, ..., 1, 100)` 逐字节阻塞发送到 USART1，接线或波特率（115200）不对就什么都没有。
3. **链接期丢浮点**：newlib-nano 默认剥离浮点格式化，工具链文件里已用 `-Wl,-u,_printf_float -Wl,-u,_scanf_float` 强制拉入。若自建工程或改链接参数，`%f` 会被静默丢弃，只剩 `\r\n`。
4. **在 ISR 里打印**：115200 下单行约 4~5 ms，放进 `fast_tick` 会直接撑爆 2 ms 控制周期，表现为"一加打印就失控"。**ISR 内禁止打印**，遥测一律放 `slow_tick`。

#### Case D：把 `delay_us()` 换成 DWT 计数器后，TIM2 一来就冻死

- **本项目实测坑**：`DWT->CYCCNT` 在第一次 TIM2 中断到来时会停止递增（使能位仍为 1、无 fault），导致 `delay_us()` 的等待条件永远不满足，在中断里死等。

- **现状**：`delay.c` 已改用 `TIM7->CNT`（1 MHz、ARR=999）做微秒基准，`micros() = uwTick * 1000 + TIM7->CNT`。

- **结论**：不要为了"更精确的微秒延时"把 `delay_us()` 改回 DWT/CYCCNT——这条路径在本项目上已被验证为不可用。

#### Case E：LQR 有输出，但车体越倒越快

按"传感器 → 控制器 → 执行器"三段查符号，不要同时改多个地方：

1. **传感器**：车向前倾时，`mpu6050_get_angle()` 与 `mpu6050_get_rate()` 的符号是否同向、是否符合你的定义。
2. **控制器**：`u = -(K0·angle + K1·rate)` 在车向前倾时应输出让轮子向前追的符号。若不对，先只改 LQR 的符号。
3. **执行器**：`Motor_SetTarget(+2)` 两轮是否都向前。若某轮反向，改该轮 `enc_dir/foc_dir`，不要改 LQR。

另外确认 `u * 0.5f` 后每轮目标没有小到被静摩擦吃掉；如果 `u` 只有 0.1，轮子可能根本不转，看起来像"控制没生效"。

### 9.4 观测手段

- **GPIO 翻转 + 示波器/逻辑分析仪**：在 ISR 首尾各塞一行空闲引脚翻转，直接读出"ISR 占空比 = 高电平时间 / 中断周期"，这是判断中断饥饿最快的方法。

- **DWT 周期计数**（仅用于测耗时，勿用于延时）：

```
set var CoreDebug->DEMCR = CoreDebug->DEMCR | 0x01000000
set var DWT->CTRL      = DWT->CTRL | 1
p DWT->CYCCNT            # 差值 / 168e6 即为秒，×1e6 为微秒
```

- **串口 CSV**：打开 `User_app/telemetry.c` 里注释掉的一行，串口助手中存盘后用脚本画图。平衡整定建议至少记录：`angle, rate, speed_l, speed_r, u_l, u_r, lqr_u`。重点看：倾角与角速度是否同相、`lqr_u` 是否长期饱和、两轮速度是否跟随同一目标。

- **map 文件**：`build/Debug/wheel_foot.map` 查符号地址与 RAM/Flash 占用；构建末尾的 `--print-memory-usage` 也会直接打印区域占用。

- **用 Debug preset 调试**：`-O0 -g3` 下变量可读；Release 的 `-Os` 会把局部变量优化掉，GDB `p` 的结果不可信。

### 9.5 默认关闭的调试设施（排查前先打开）

`freertos/FreeRTOSConfig.h` 当前配置会让以下问题**静默发生**：

| 配置项 | 当前值 | 后果 |
| - | - | - |
| `configCHECK_FOR_STACK_OVERFLOW` | 0 | 栈溢出不被检测，只表现为随机 HardFault 或变量被踩 |
| `configUSE_MALLOC_FAILED_HOOK` | 0 | 堆不足时 `xTaskCreate` 静默失败，只能从框架日志 `task create failed` / `'lqr' init FAILED` 间接看出 |
| `configUSE_TRACE_FACILITY` | 0 | `vTaskList()` 不可用，看不到任务状态与栈余量 |
| `INCLUDE_uxTaskGetStackHighWaterMark` | 未定义（默认 0） | `uxTaskGetStackHighWaterMark()` 调不到 |

排查阶段建议把前两项置 1，并实现 `vApplicationStackOverflowHook` / `vApplicationMallocFailedHook`（打印任务名后停机），能省掉大量猜测。开销参考：`mod_mgr` 任务栈 512 words（2 KB）、`lqr` 任务栈 256 words（1 KB）、heap 总量 26 KB。

## 10. 文档索引

- [module_mgr_guide.md](file:///home/MC/Embed/wheel_foot/Framework/module_mgr_guide.md)：模块管理器心智模型、两级 tick 选择、新增模块步骤、常见坑
- `wheel_foot.ioc`：外设与时钟的事实来源
- `build/Debug/wheel_foot.map`：符号与内存布局（构建后生成）
- `User_app/FOC.c`：速度环、零电角标定、SVPWM 输出
- `User_app/lqr_ctrl.c`：当前两状态 LQR 与任务节拍
- `User_driver/mpu6050.c`：互补滤波与姿态输出
