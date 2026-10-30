# wheel_foot

> 面向轮足机器人底盘的 STM32F4 控制固件：**FOC 电机驱动 + LQR 姿态控制 + 模块化调度框架**。
> 纯 C（C11）、裸机 HAL 与 FreeRTOS 混合调度、CMake + arm-none-eabi-gcc 构建，全部依赖随仓库内联，可离线复刻。

---

## 1. 项目定位

这是一个"未知能不能能跑起来（我还没跑通/(ㄒoㄒ)/~~）、也能看清楚（？存疑？）"的轮足机器人控制固件：把 FOC 速度闭环、IMU 姿态解算、LQR 平衡控制、舵机总线、串口遥测放在同一套**模块描述符框架**下注册、按序初始化、按节拍派发。

当前阶段是可上电运行的实验平台：单轮（左轮）FOC 速度闭环已跑通（含上电零电角标定），右轮硬件通路与 `Motor_t` 实例已就绪，LQR 的 K 矩阵已按 4 状态维度给出，但整机平衡闭环仍在推进中（详见 [§6 局限](#6-已知局限与改进方向)）。

---

## 2. 硬件平台与资源映射

**MCU**：STM32F407VETx（Cortex-M4F，168 MHz，512 KB Flash / 192 KB SRAM 含 64 KB CCM），CubeMX 工程 `wheel_foot.ioc`。

| 功能 | 外设 / 引脚 | 配置 |
|---|---|---|
| 左轮三相 PWM | TIM1：PE9 / PE11 / PE13 | ARR=4200，载波 ≈40 kHz，单端输出 |
| 右轮三相 PWM | TIM3：PA6 / PA7 / PB0 | ARR=4200，载波 ≈20 kHz，单端输出 |
| 左轮编码器 | AS5600，软件 I2C：PB6(SCL) / PB7(SDA) | 12 bit / 4096 CPR，半周期 2 µs ≈250 kHz |
| 右轮编码器 | AS5600，硬件 I2C1：PB8 / PB9 | Fast Mode 400 kHz，轮询读取 |
| IMU | MPU6050，软件 I2C：PB10 / PB11 | ±2000 dps（16.4 LSB/°/s），10 ms 采样 |
| 调试串口 | USART1 | 115200 8N1，`printf` 重定向到此 |
| 舵机总线 | USART2 | 115200 8N1，DMA + Idle 中断收包（STS3032 协议） |
| 控制节拍 | TIM2 | PSC=83，ARR=1999，**2 ms / 500 Hz**，NVIC 抢占优先级 5 |
| HAL 时基 | TIM7 | 1 ms `HAL_IncTick()`，优先级 15（与 RTOS tick 解耦） |

---

## 3. 技术栈与工具链

| 项目 | 选型 |
|---|---|
| 语言 / 标准 | C11（`-std=gnu11`，`CMAKE_C_EXTENSIONS ON`） |
| HAL | STM32Cube FW_F4 **V1.28.3**（随仓库内联） |
| RTOS | FreeRTOS kernel **V11.1.0**，heap_4，`configTOTAL_HEAP_SIZE = 26 KB` |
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

# 产物：build/Debug/wheel_foot.elf / .hex / .bin / .map
```

```bash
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

VSCode 下等价操作：`Tasks: Run Task → start-openocd` + `F5 (OpenOCD Debug)`。
⚠️ `.vscode/launch.json` 中 `miDebuggerPath` 是本机绝对路径（`D:\arm-gcc\bin\arm-none-eabi-gdb.exe`），复刻时需改成自己的工具链路径。

参考体积（Debug `-O0` 实测）：`text 75 412 B / data 944 B / bss 30 352 B`。

---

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
module_register(&mod_lqr);        // init_order = 15  ← 依赖电机已就绪
module_register(&mod_telemetry);  // init_order = 20
module_init_all();                // 按 init_order 升序逐个 init
module_mgr_start();               // 创建 1 ms 基准的管理任务
HAL_TIM_Base_Start_IT(&htim2);    // 快 tick 最后开：ISR 首次触发时全员已就绪
vTaskStartScheduler();
```

- **两级 tick**：`fast_tick` 跑在 TIM2 中断（硬实时，仅 `mod_bldc_foc`）；`slow_tick` 跑在管理任务里按 `tick_period_ms` 轮询（`mpu6050` 10 ms、`sts3032` 100 ms、`telemetry` 100 ms）。
- **状态机**：`IDLE → REGISTERED → READY`（init 失败进 `ERROR`），只有 `READY` 的模块才会被派发；支持运行时 `module_init / module_deinit / module_unregister`，可在不重编译的前提下停用某个功能。
- **依赖表达**：不用回调钩子，只用 `init_order` 排序（链表按升序插入，同序保持注册先后），被依赖者 order 更小。
- **临界区兼容**：调度器启动前 `taskENTER_CRITICAL()` 不可用（`uxCriticalNesting` 初值异常会导致中断永久关闭、TIM7 时基冻结），框架按 `xTaskGetSchedulerState()` 自动降级为 `__disable_irq()/__enable_irq()`。

详细用法与踩坑记录见 [`Framework/module_mgr_guide.md`](Framework/module_mgr_guide.md)。

### 4.3 控制链路

```
lqr_task (5 ms, prio 25)
   ├─ mpu6050_get_angle() / mpu6050_get_rate()      ← 10 ms 互补滤波结果
   └─ Motor_SetTarget(&motor_left/right, u * 0.5)   ← 只写目标值，不碰硬件

TIM2 ISR (2 ms, prio 5)
   └─ module_fast_tick() → bldc_mod_fast_tick()
        └─ Motor_ControlTick(&motor_left)
             1. enc.get_angle()          一次 I2C 读数，角度与速度共用
             2. enc.get_velocity(angle)  单点差分 + 一阶低通（Tf = 0.17 s）
             3. err = target − enc_dir × vel
             4. 换向检测 → 清积分；输出饱和且同向 → 停积分
             5. u = kp·err + ki·∫err + kd·Δerr，限幅 ±6 V
             6. 逆 Park / 逆 Clark + 中点偏移（SVPWM 马鞍波）→ 三相占空比
```

`Motor_t` 把原先散落的全局量（极对数、零电角、积分、滤波状态、PWM 句柄…）收进实例，**新增电机只需再定义一个实例并加进 `s_motors[]`**，控制逻辑零复制；左右轮机械镜像造成的方向差异只通过 `enc_dir` / `foc_dir` 两个符号位吸收。

### 4.4 三条时间基准互相独立

| 基准 | 来源 | 服务对象 | 调整它会影响谁 |
|---|---|---|---|
| 控制节拍 | TIM2（2 ms，prio 5） | FOC 速度环 | 只影响控制周期 |
| HAL 时基 | TIM7（1 ms，prio 15） | `HAL_Delay` / `HAL_GetTick` / `micros()` | 只影响毫秒级超时 |
| RTOS 滴答 | SysTick（1 kHz） | `vTaskDelay` / 任务调度 | 只影响调度 |

因此把控制周期从 1 ms 改成 2 ms（降 CPU 负载）不会连带影响 `HAL_Delay` 精度或 RTOS 时基——这是与"用 SysTick 同时兼做 HAL 时基"的常规做法最大的差别。

---

## 5. 突出优点

1. **框架级可插拔，而不是"注释大法"**：加/停功能是 `module_register` / `module_deinit` 一行的事，初始化顺序由 `init_order` 声明式表达，不靠 `main.c` 里的人工排序。
2. **中断预算被显式管理**：控制周期 2 ms，单轮编码器读取 ≈0.5 ms（软件 I2C），两轮全开按 ≈0.65 ms 估算（+硬件 I2C1 400 kHz ≈0.12 ms），占比 25%~33%；且**整个控制周期只读一次编码器**（角度与速度共用同一读数），避免二次 I2C 挤爆 ISR、饿死优先级 15 的 SysTick/TIM7。
3. **中断上下文零打印**：遥测与姿态解算全部落在任务侧，ISR 只做控制计算。
4. **遥测采用拉取式（getter）而非队列**：通道数少（≤10）、频率固定（10 Hz）的场景下，队列带来的内存、切换与锁开销没有收益；`telemetry.c` 集中管格式，模块只暴露快照，职责清晰。
5. **针对 BLDC 实际毛病的控制细节**：换向瞬间清积分（消除反向迟滞）、饱和时停积分（抗 windup）、标定期间强制屏蔽速度环、重新标定后清空历史状态。
6. **上电零电角标定可重入**：`Motor_Calibrate()` 用固定电角度（`_3PI_2`）施加 3 V 拉转子 3 s，再按当前机械角反算零电角，重复标定不叠加误差，支持运行中重新标定。
7. **双编码器通道互不污染**：软件 I2C 路径与硬件 I2C1 路径状态完全独立，同一套 FOC 代码可混用两种读取方式，便于逐台迁移到硬件 I2C。
8. **构建链条完整且可诊断**：`compile_commands.json` 供 clangd 索引；链接期 `--print-memory-usage`、`-Wl,-Map` 保留 map；`-u _printf_float` 显式修复 newlib-nano 静默丢弃 `%f` 的经典坑。
9. **全部依赖内联**：HAL / CMSIS / FreeRTOS 全在仓库里，无 submodule、无包管理器、无网络依赖，离线也能复刻。

---

## 6. 已知局限与改进方向

| 局限 | 现状 / 影响 | 建议方向 |
|---|---|---|
| **无电流环** | 只做 q 轴电压指令 `Uq`，`Ud` 占位未用；转矩随母线电压与反电动势漂移，低速重载误差大 | 增加相电流采样（INA240/ACS712 + ADC 注入组），做 Id=0 的双电流环 |
| **右轮控制未启用** | `bldc_mod_fast_tick()` 中右轮循环被注释，仅左轮闭环；LQR 已给两轮下发目标 | 取消注释即可启用，但需先确认右轮编码器与相序方向 |
| **软件 I2C 在 ISR 内忙等** | 单次 ≈0.5 ms，已占 2 ms 周期的 1/4，扩电机或提频即超预算 | 改 DMA/异步读取，或迁移到硬件 I2C2（PB10/PB11 正是 I2C2 引脚） |
| **速度环带宽受滤波主导** | 一阶低通 `Tf = 0.17 s`（≈0.9 Hz），环路延迟主要来自滤波而非采样率 | 提升动态应优先减小 `Tf`，而非提高控制频率 |
| **测速量化噪声偏大** | 4096 CPR、2 ms 单点差分量化噪声约 ±0.77 rad/s，现完全依赖低通压制 | 多点差分窗口 / 观测器 / 编码器插值，用延迟换噪声 |
| **PID 微分项未除 `dt`** | `kd·(err − last_err)` 与采样周期耦合，改控制周期需重调 `kd` | 改为 `kd·Δerr/dt`，让参数与周期解耦 |
| **开机会阻塞约 3 s/电机** | 零电角标定期间 PWM 已开、调度器未启动 | 标定结果存 Flash，正常启动跳过；或标定下沉到独立任务 |
| **遥测吞吐低** | 100 ms 一次 `printf`，单行阻塞 4~5 ms；当前只输出 `lqr_u`（完整 CSV 行留在注释中） | 改 DMA 发送 / 独立串口 / 二进制帧，再提采样率 |
| **LQR 尚未用满 4 状态** | `K[4]` 已给出，实际仅用倾角 + 角速度，位移/轮速项被注释 | 补齐位移与轮速反馈，做状态观测与 K 的实机整定 |
| **舵机控制仍是实验代码** | `sts3032_mod_Control()` 固定发送一次位置指令作为总线自测 | 做协议读写封装 + 关节闭环 |
| **无保护与故障处理** | 无过流/过温/堵转检测，无编码器失效降级策略，`Error_Handler()` 死循环 | 加电流/温度监控、编码器超时降级、故障日志 |
| **无自动化测试 / CI** | 验证靠上板与 GDB 观察，控制环无回归测试 | 抽出算法层做宿主机单元测试，CI 跑编译 + 静态分析 |

---

## 7. 目录结构

```
wheel_foot/
├── Core/              CubeMX 生成：main / tim / usart / i2c / dma / gpio / it / msp
├── Drivers/           STM32F4xx HAL + CMSIS（内联）
├── BSP/               板级支持：软件 I2C 总线对象（IIC.c/h）
├── Framework/         模块管理器 + 使用指南
├── User_driver/       器件驱动与算法：AS5600 / MPU6050 / STS3032 / PID / filter / foc_utils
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


---

## 9. 故障排查手册

排查顺序固定为四层：**时基 → 调度 → 控制环 → 算法/硬件**。跳过前两层直接猜算法，是这类固件最常见的误判来源（例如"卡死在 `delay_us`"其实是被高优先级 ISR 饿死，见 [9.3 Case A](#case-a调试器总停在-delay_us不是死循环)）。

### 9.1 五分钟分层定位

接好 GDB（`openocd -f openocd.cfg` + `target remote :3333`）后按 `Ctrl+C` 暂停，依次执行：

```gdb
# 1) 时基是否活着（两条命令各执行两次，看数值是否变化）
p uwTick
p TIM7->CNT

# 2) 调度器是否在跳
p xTaskGetTickCount()
p uxTaskGetSchedulerState()      # 2 = taskSCHEDULER_RUNNING

# 3) 控制环是否在跑（隔 1 秒各读一次，应变化）
p motor_left.ready               # 1 = PWM 已开且零电角已标定
p motor_left.tel_speed           # 滤波后速度 rad/s
p motor_left.tel_u               # 限幅后 q 轴电压 V
p lqr_get_u()

# 4) 框架与内存
p module_count()
p xPortGetFreeHeapSize()         # heap_4，总量 26 KB
```

| 观察结果 | 结论 | 去向 |
|---|---|---|
| `uwTick` 与 `TIM7->CNT` 都不变 | CPU 被高优先级 ISR 占满，或全局中断被关 | 9.3 Case A |
| `uwTick` 在涨、`xTaskGetTickCount()` 不动 | RTOS tick 被屏蔽，或 SysTick 优先级高于 `configMAX_SYSCALL_INTERRUPT_PRIORITY` | 查 NVIC 优先级配置 |
| 调度正常、`tel_u` 恒为 0 | 电机未就绪 / 目标为 0 / 限幅过小 | 看 `ready`、`enabled`、`u_limit` |
| `tel_vel` 有值、`tel_speed` 恒为 0 | 低通首拍未填满，或 `micros()` 异常 | 复位后重看；确认 TIM7 未被停 |
| 全部正常但仍不转 | 硬件层：驱动器使能、母线电压、相序 | 示波器看 TIM1/TIM3 三相占空比是否对称 |

### 9.2 症状速查表

| 症状 | 高概率原因 | 定位手段 | 处理 |
|---|---|---|---|
| 调试器反复停在 `delay_us()` / IIC 位翻转 | ISR 时长 ≥ 中断周期，CPU 饥饿（不是死循环） | 连读两次 `TIM7->CNT`；算 ISR 占空比 | 恢复 TIM2 2 ms；降 ISR 负载 |
| `uwTick` 冻结 | TIM2 长期抢占 TIM7，或临界区未退出 | `p uwTick` 两次对比 | 见 Case A |
| 停在 `Error_Handler()` | HAL 初始化失败（HSE / PLL / 外设） | `bt` 看调用栈 | 查 8 MHz 晶振与 PLLM=4 / PLLN=168 / PLLP=2 |
| 上电即 HardFault | 栈溢出、野指针、ISR 里调阻塞 API | `p SCB->CFSR`、`p SCB->HFSR`、`bt` | 加任务栈；ISR 内禁用 `printf`/`HAL_Delay` |
| `printf` 无输出 / `%f` 打印为空 | 串口未通；newlib-nano 剥离浮点格式化 | 逻辑分析仪看 TX；查链接参数 | 见 Case C |
| 电机完全不转 | `ready=0`（标定未跑完）、`enabled=0`、PWM 未启动 | `p motor_left.ready/enabled/tel_u` | 看串口是否打印 `zero_elec=` |
| 一给目标就飞车 / 等幅振荡 | `enc_dir` 或 `foc_dir` 与实际接线不符，速度环变成正反馈 | 手转轮子，看 `tel_speed` 符号与目标是否同向 | 翻转对应符号位 |
| 换向迟滞，"给反向要等一下" | 积分残留 | 换向瞬间读 `tel_u` 是否仍指原方向 | 已有换向清积分；确认 `last_dir` 逻辑未被绕过 |
| 稳态低频抖动 / 嗡嗡 | 单点差分量化噪声（±0.77 rad/s）+ `kp/kd` 偏大 | 对比 `tel_vel`（未滤波）与 `tel_speed` | 降 `kp/kd`，或增大 `speed_lpf.Tf` |
| 阶跃响应 0.3~0.5 s 才到位 | `Tf = 0.17 s` 把带宽压到约 0.9 Hz | 给阶跃看 `tel_speed` 上升时间 | 把 `Tf` 降到 10~20 ms 试探 |
| 每次上电 `zero_elec` 都不同 | 标定电压不足，转子没被真正拖动 | 连续多次上电对比串口打印值 | 见 Case B |
| 编码器读数恒 `0xFFFF` / `cpr=0` | AS5600 无应答：供电、上拉、7 位地址 `0x36`、接线 | 串口告警 `I2C read failed!`；示波器看 SCL | 补 4.7 kΩ 上拉，核对 PB6/PB7 与 PB8/PB9 |
| 右轮完全不响应 | `bldc_mod_fast_tick()` 右轮循环仍是注释 | 看 `User_app/FOC.c` 里 `s_motors[]` 的使用处 | 取消注释；先确认 I2C1 通道无告警 |
| `module_mgr: task create failed` | FreeRTOS 堆不足（26 KB） | `p xPortGetFreeHeapSize()` | 加 `configTOTAL_HEAP_SIZE` 或减任务栈 |
| 一开遥测，姿态就变卡 | `printf` 单行阻塞 4~5 ms，挤占 `mpu6050` 的 10 ms 慢 tick | 看 `slow_tick` 节拍是否漂移 | 降频、改 DMA 发送、或换独立串口 |

### 9.3 四个典型故障

#### Case A：调试器总停在 `delay_us()`，不是死循环

- **现象**：程序像冻住，`Ctrl+C` 后反复停在 `delay_us()` 的 while 或 `IIC.c` 的位翻转上。
- **判据**：`TIM7->CNT` 仍在递增 → `delay_us()` 不可能死循环（它唯一的退出条件就是 TIM7 计数变化）。真正的因是 TIM2 ISR 时长 ≥ 中断周期，CPU 几乎全耗在 ISR 内，调试器随机采样自然命中 ISR 里最热的那几行。
- **本项目实测**：曾把 TIM2 设成 `Period = 500-1`（0.5 ms），而单轮 ISR（软件 I2C 读 AS5600 ≈420 µs + 控制计算）≈470~500 µs，占用接近 100%；优先级 5 的 TIM2 长驻使优先级 15 的 SysTick/TIM7 被长期抢占，任务停摆、`uwTick` 停止增长。
- **处理**：TIM2 恢复 `PSC=84-1 / ARR=2000-1`（2 ms / 500 Hz），同时把 `Motor_t.dt` 改回 `0.002f`；恢复后 ISR 占用约 25%。
- **铁律**：改 TIM2 周期必须同时改 `wheel_foot.ioc`、`Core/Src/tim.c` 与 `Motor_t.dt`，只改一处会在下次 CubeMX 生成时被打回。

#### Case B：零电角标定"延迟上电才正常"

- **现象**：MCU 先上电、驱动后上电时运行正常；两者同时上电就转向异常或抖动。
- **机理**：`Motor_Calibrate()` 在启动阶段施加 `ZERO_ANGLE_CAL_V = 3 V` 拉转子 3 s。若驱动未上电（或电压不足），转子实际没被拖动，`zero_electric_angle` 记录的是随机机械位置；偶尔这个随机值恰好给出正确方向的转矩，形成"假性正常"。
- **判据**：连续多次上电，对比串口打印的 `zero_elec=`，数值不一致即说明标定在随机位置上完成。
- **处理**：保证标定时母线已上电且电压足够（提高 `ZERO_ANGLE_CAL_V` 或延长 `ZERO_ANGLE_CAL_DELAY`），并始终用"同时上电"验证，不要用上电时序掩盖标定缺陷。

#### Case C：`printf` 没有输出 / 只有空行 / 浮点全打不出来

按顺序排除三个独立原因：

1. **物理链路**：`printf` 经 `__io_putchar()` → `HAL_UART_Transmit(&huart1, ..., 1, 100)` 逐字节阻塞发送到 USART1，接线或波特率（115200）不对就什么都没有。
2. **链接期丢浮点**：newlib-nano 默认剥离浮点格式化，工具链文件里已用 `-Wl,-u,_printf_float -Wl,-u,_scanf_float` 强制拉入。若自建工程或改链接参数，`%f` 会被静默丢弃，只剩 `\r\n`。
3. **在 ISR 里打印**：115200 下单行约 4~5 ms，放进 `fast_tick` 会直接撑爆 2 ms 控制周期，表现为"一加打印就失控"。**ISR 内禁止打印**，遥测一律放 `slow_tick`。

验证：看 link map 里是否真的链入了 `_printf_float`，用逻辑分析仪看 USART1 TX 有无波形。

#### Case D：把 `delay_us()` 换成 DWT 计数器后，TIM2 一来就冻死

- **本项目实测坑**：`DWT->CYCCNT` 在第一次 TIM2 中断到来时会停止递增（使能位仍为 1、无 fault），导致 `delay_us()` 的等待条件永远不满足，在中断里死等。
- **现状**：`delay.c` 已改用 `TIM7->CNT`（1 MHz、ARR=999）做微秒基准，`micros() = uwTick * 1000 + TIM7->CNT`。
- **结论**：不要为了"更精确的微秒延时"把 `delay_us()` 改回 DWT/CYCCNT——这条路径在本项目上已被验证为不可用。

### 9.4 观测手段

- **GPIO 翻转 + 示波器/逻辑分析仪**：在 ISR 首尾各塞一行空闲引脚翻转，直接读出"ISR 占空比 = 高电平时间 / 中断周期"，这是判断中断饥饿最快的方法。
- **DWT 周期计数**（仅用于测耗时，勿用于延时）：
  ```gdb
  set var CoreDebug->DEMCR = CoreDebug->DEMCR | 0x01000000
  set var DWT->CTRL      = DWT->CTRL | 1
  p DWT->CYCCNT            # 差值 / 168e6 即为秒，×1e6 为微秒
  ```
- **串口 CSV**：把 `User_app/telemetry.c` 里注释掉的完整 CSV 行打开（`t_ms,imu_angle,imu_rate,foc_speed,foc_err,foc_u,lqr_u`），串口助手中存盘后用脚本画图；重点看 `foc_speed` 的阶跃上升时间与 `foc_u` 是否长期饱和。
- **map 文件**：`build/Debug/wheel_foot.map` 查符号地址与 RAM/Flash 占用；构建末尾的 `--print-memory-usage` 也会直接打印区域占用。
- **用 Debug preset 调试**：`-O0 -g3` 下变量可读；Release 的 `-Os` 会把局部变量优化掉，GDB `p` 的结果不可信。

### 9.5 默认关闭的调试设施（排查前先打开）

`freertos/FreeRTOSConfig.h` 当前配置会让两类问题**静默发生**：

| 配置项 | 当前值 | 后果 |
|---|---|---|
| `configCHECK_FOR_STACK_OVERFLOW` | 0 | 栈溢出不被检测，只表现为随机 HardFault 或变量被踩 |
| `configUSE_MALLOC_FAILED_HOOK` | 0 | 堆不足时 `xTaskCreate` 静默失败，只能从框架日志 `task create failed` / `'lqr' init FAILED` 间接看出 |
| `configUSE_TRACE_FACILITY` | 0 | `vTaskList()` 不可用，看不到任务状态与栈余量 |
| `INCLUDE_uxTaskGetStackHighWaterMark` | 未定义（默认 0） | `uxTaskGetStackHighWaterMark()` 调不到 |

排查阶段建议把前两项置 1，并实现 `vApplicationStackOverflowHook` / `vApplicationMallocFailedHook`（打印任务名后停机），能省掉大量猜测。开销参考：`mod_mgr` 任务栈 512 words（2 KB）、`lqr` 任务栈 256 words（1 KB）、heap 总量 26 KB。

---

## 10. 文档索引

- [`Framework/module_mgr_guide.md`](Framework/module_mgr_guide.md)：模块管理器心智模型、两级 tick 选择、新增模块步骤、常见坑
- `wheel_foot.ioc`：外设与时钟的事实来源
- `build/Debug/wheel_foot.map`：符号与内存布局（构建后生成）

