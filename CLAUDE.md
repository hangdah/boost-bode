# CLAUDE.md

## 项目定位

`dah_boost_bode` 是基于 TMS320F28335 的同步整流 Boost Bode 扫频工程，正在从原 600 W Boost 控制固件整理而来。需求包含功率级响应、电流环环路增益和电压环环路增益，并保留测量模式切换能力。

当前只完成文档与基础结构整理，尚无扫频算法、测量模式枚举、逐频状态机或结果协议。不要把需求写成已实现功能。具体需求和后续功能边界见 `README.md`，硬件参数以 `600w_boost_spec.md` 为准。

## 修改约束

- 默认中文交流；先理解代码再修改，保持原命名、编码和各文件换行方式，不扩大无关 diff。
- 不因改为扫频工程而调整 PWM、死区、标定、控制增益、保护阈值或启动输出行为。
- 不擅自删除保留模块、用户修改或恢复用户已删除的旧文档；不自动提交或推送。
- 沿用现有目录和函数接口，减少纯转调层；不引入未经要求的依赖或复杂框架。
- 新增嵌入式注释优先英文；MATLAB 图题、坐标轴、图例和图内文字使用英文。

## 当前入口与模块职责

- `main.c`：依次调用 `BoostApp_Init()`、`BoostScheduler_Start()`，循环执行后台任务。
- `APP/boost_app.c`：唯一静态 `BoostController` 对象及 `GetBoostHandle()`；直接顺序初始化控制参数和板级外设；保留 MCU/PIE 初始化辅助函数。
- `APP/APP_Libraries/boost_app.h`：应用接口和句柄声明，仅包含 `control_types.h`；使用控制函数的文件应包含对应接口头文件。
- `control_config.c`：模式、标定、PI/SMC 和前馈参数。
- `control_algorithm.c`：PI、SMC、前馈和快速控制运算。
- `control_sampling.c`：ADC 结果换算和 IIR。
- `control_pwm.c`：PWM 参数、占空比更新和启停。
- `control_state.c`：状态机、软启动及软件保护函数。
- `adc.c`：SEQ1 主路径为采样 → 控制计算 → PWM 更新；Timer1 每 5 ms 调用 `State_M()`。
- `function.h` 保留兼容聚合接口，当前中断模块直接包含所需接口。
- `timer0.c`、`mppt.c`、`exit.c` 未在当前启动流程启用；SCI 默认开启，DAC 默认关闭。

## 当前固件摘要

- 硬件：600 W，输入 30–60 V，输出目标 75 V，160 kHz，46 μH ±20%。完整电容规格见硬件文档。
- 默认双环 PI、软启动开启。输入电压前馈关闭，输出电流前馈开启，增益分别保留 1.0 和 0.5。
- 电流 PI：Kp=0.015、Ki=75；电压 PI：Kp=0.01、Ki=25，输出限幅 0–14 A；占空比 0.1–0.7。
- `Init → Wait（约 1.5 s）→ Rise → Run`；Rise 自动使能 PWM，电压参考 60→75 V，步长 0.015 V/5 ms。Err 关闭 PWM。
- SOCA 每 PWM 周期触发 SEQ1；`INT_MOD_SEQ1=1`，控制调用静态估计约 80 kHz，`pwm.Ts=12.5 μs`，必须 GPIO 实测。SEQ2 的 PWM 触发关闭。
- 有效采样使用真实标定值，固定测试赋值仅为注释。RESULT0–3 为 IL、Vout、Vin、Iout，IIR 系数 0.001。
- IL 当前标定为 `13.328*x-0.0632`；Vout 为 `39.749*x-0.1848`；Vin 为 `25.151*x-0.3459`；Iout 为 `4.9667*x-0.0147`，x 是 ADC 电压。
- `PWM_Values_Init()` 设置死区 0.2 μs，即 DBRED/DBFED 写入 30 个 TBCLK；实际波形需上板核对。
- 输入前馈使用 VRef 倒数缓存；输出前馈每次有效调用保留 `/Vin`，约 50 ms 渐入，失效清零后重新渐入。
- Timer1 的 `SlowP(p)` 被注释，`ShortOff()` 未被调度，软件保护未周期执行；硬件 TZ1 保留。
- SCI 115200 baud，快照分频 400，当前 CSV 为 `Vin,Vout,IL,u`。MATLAB 默认第四列标签仍是 Iout，使用时需修改通道设置。

## 扫频接入原则（待实现）

将测量模式与现有开环/单环/双环 `CtrlMode` 分开。功率级、电流环和电压环分别定义工作点、注入点、响应信号和计算约定；不得将参考值到输出的响应直接称为环路增益。

优先复用快速 ADC ISR 做同步扰动和采集、Timer1 做低速调度、后台做通信。频率范围、幅值、频点数、稳定周期数、测量周期数及解调方法尚未确定。应记录滤波、前馈、闭环状态与限幅有效性，明确测量包含哪些数字处理环节。普通 SCI 波形快照不能替代同步扫频采集。

## 构建与验证

CCS 项目使用 TI C2000 Compiler `22.6.1.LTS`、FPU32、COFF。设备源文件与链接文件在 `DSP2833x_Librsries/`，公共及设备头文件与浮点库在 `Libraries/`。时间关键函数保留 `.TI.ramfunc`，Flash 拷贝在 `boost_app.c`。

`Debug/` 是生成输出，现有 makefile 含旧工程绝对路径，需 CCS 重新生成后构建，不手工修补。优先 Debug；Release 的包含路径和库配置需单独核对。验证以实际执行结果为准，不能将静态检查或单文件编译称为完整构建或硬件验证。

控制、ADC、PWM、中断、前馈和后续扫频行为变化时，同步更新 `README.md`、`CLAUDE.md` 和 `AGENTS.md`。上板检查先禁用 PWM、限流供电，再核对采样、死区、Trip、时序和工作点；记录实际输入、负载和测量配置。
