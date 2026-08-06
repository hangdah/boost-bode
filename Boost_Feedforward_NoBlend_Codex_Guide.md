# Boost 前馈重构与除法优化指南（删除 Blend，以控制框图为准）

## 1. 文档用途

本文档用于直接指导 Codex 修改 F28335 Boost 控制工程中的前馈代码。

本次重构以现有控制框图为唯一主要依据，目标是：

1. 完全删除前馈 Blend 平滑接入/退出机制；
2. 恢复与控制框图一致的两路前馈公式和叠加位置；
3. 尽可能减少 ADC 中断实时路径中的浮点除法；
4. 保持原有 PI、限幅、抗饱和、模式互斥、软启动和故障保护逻辑；
5. 不对无关代码进行大范围重构。

Boost 目标参数：

| 项目 | 参数 |
| --- | --- |
| 拓扑 | 同步整流 Boost |
| 功率 | 600 W |
| 输入电压 | 30～60 V |
| 输出电压参考 | 75 V |
| 开关频率 | 160 kHz |
| PWM 周期 | 6.25 us |
| 电感 | 46 uH ±20% |

---

## 2. 必须遵循的控制结构

### 2.1 输出电流前馈

输出电流前馈应按照控制框图计算：

$$
I_{ref,ff}=K_{IoutFF}\frac{V_{ref}I_{out}}{V_{in}}
$$

控制框图中的前馈系数为：

$$
K_{IoutFF}=0.5
$$

输出电流前馈与电压 PI 的输出相加，得到电流参考：

$$
I_{ref}=I_{ref,PI}+I_{ref,ff}
$$

对应代码关系：

```c
p->ctr.I_Ref = Control_Clamp(
    p->ctr.IRefFeedback + p->ctr.IRefFF,
    p->ctr.V_Loop.OutMin,
    p->ctr.V_Loop.OutMax);
```

### 2.2 输入电压前馈

输入电压前馈应按照控制框图计算：

$$
D_{ff}=K_{VinFF}\left(1-\frac{V_{in}}{V_{ref}}\right)
$$

建议初始使用：

$$
K_{VinFF}=1
$$

输入电压前馈与电流 PI 的输出相加，得到最终占空比指令：

$$
D=D_{PI}+D_{ff}
$$

对应代码关系：

```c
p->ctr.u = Control_Clamp(
    p->ctr.DutyFeedback + p->ctr.DutyFF,
    p->ctr.MIN_Duty,
    p->ctr.MAX_Duty);
```

### 2.3 与旧代码的关键区别

旧代码中的输入电压前馈为：

```c
VinFFGain * (1.0f - Vin / Vout)
```

本次必须改为控制框图中的：

```c
VinFFGain * (1.0f - Vin / V_Ref)
```

旧代码中的输出电流前馈为：

```c
IoutFFGain * Vout * Iout / Vin
```

本次必须改为控制框图中的：

```c
IoutFFGain * V_Ref * Iout / Vin
```

也就是说，两路公式均使用电压参考 `V_Ref`，不要再使用实测输出电压 `Vout` 代替。

---

## 3. Blend 的处理要求

### 3.1 必须删除的内容

从控制结构体、初始化、复位函数和实时计算函数中删除以下成员及所有引用：

```c
float VinFFBlend;
float IoutFFBlend;
float VinFFBlendTime;
float IoutFFBlendTime;
```

如果上一版优化已经新增以下成员，也一并删除：

```c
float VinFFBlendStep;
float IoutFFBlendStep;
```

删除整个函数：

```c
Feedforward_UpdateBlend()
```

同时删除：

- `Ts / BlendTime` 的计算；
- Blend 的递增和递减；
- `DutyFF = VinFFBlend * dutyCalculated`；
- `IRefFF = IoutFFBlend * currentCalculated`；
- 所有 Blend 初始化、复位和注释；
- 所有以“平滑接入、渐入、渐退、软切换”为目的的前馈逻辑。

不要通过改名或增加新的渐变系数变相保留 Blend。

### 3.2 删除 Blend 后的开关行为

前馈开关只保留直接使能语义：

```c
if (p->flag.VinFeedforwardEnable == 0U)
{
    Vin_Feedforward_Reset(p);
    return 0.0f;
}
```

```c
if (p->flag.IoutFeedforwardEnable == 0U)
{
    Iout_Feedforward_Reset(p);
    return 0.0f;
}
```

使能时直接计算并叠加完整前馈；关闭时立即清零对应前馈量。

这意味着运行过程中在线切换前馈可能造成 `I_Ref` 或 Duty 跳变。这是删除 Blend 后的预期行为，不得为了消除跳变擅自恢复渐变机制。实际调试时应优先在进入 `Run` 前配置好前馈开关，或在低功率、安全工况下切换。

---

## 4. 前馈适用模式

保持当前模式互斥关系，不要改变 SMC 的控制含义。

| 控制路径 | 输出电流前馈 | 输入电压前馈 | 说明 |
| --- | --- | --- | --- |
| 开环 | 禁用并复位 | 禁用并复位 | 占空比由状态机设置 |
| 单电流环 + 电流 PI | 禁用并复位 | 可使用 | `I_Ref` 由状态机设置 |
| 单电流环 + 电流 SMC | 禁用并复位 | 禁用并复位 | SMC 已含等效控制项 |
| 双环 + 电压 PI + 电流 PI | 可使用 | 可使用 | 与控制框图一致 |
| 双环 + 电压 SMC + 电流 PI | 禁用并复位 | 可使用 | 电压 SMC 已使用负载电流 |
| 双环 + 电流 SMC | 取决于外环 | 禁用并复位 | 电流 SMC 已含电压相关项 |

基础有效性检查仍应保留：

- 状态机必须处于 `Run`；
- `Vin` 必须大于安全阈值 `VinFFMin`；
- `V_Ref` 必须大于新增或复用的安全阈值；
- 输入电压前馈应满足 `Vin < V_Ref`；
- 输出电流前馈应满足 `Iout > IoutFFMin`；
- 控制模式必须允许该路前馈。

旧代码中的 `VoutFFMin` 原本用于防止 `Vin / Vout` 非法除法。公式改用 `V_Ref` 后，应检查它是否还有其他用途：

- 如果它只服务于旧前馈公式，则改为语义明确的 `VRefFFMin`；
- 如果其他控制或保护仍使用它，则保留原变量，不得直接删除；
- 不要仅因为公式换成 `V_Ref` 就删除输出欠压等独立保护。

---

## 5. 删除 Blend 后的建议函数

以下代码是实施方向。Codex 应先对照工程中的真实结构体和函数声明再修改，不要机械覆盖整份 `function.c`。

### 5.1 输入电压前馈复位

```c
static void Vin_Feedforward_Reset(BoostController *p)
{
    p->ctr.DutyFF = 0.0f;
    p->flag.VinFeedforwardActive = 0U;
}
```

### 5.2 输出电流前馈复位

如果采用后文建议的分频缓存，需要同时清除缓存和计数器：

```c
static void Iout_Feedforward_Reset(BoostController *p)
{
    p->ctr.IRefFF = 0.0f;
    p->ctr.IoutFFCounter = 0U;
    p->flag.IoutFeedforwardActive = 0U;
}
```

### 5.3 输入电压前馈实时计算

输入前馈必须使用 `V_Ref`，并优先采用后文的 `VRefInv` 缓存以消除实时除法：

```c
static float Vin_Feedforward_Compute(BoostController *p)
{
    float dutyCalculated;
    Uint16 modeAllowed;

    modeAllowed = (Uint16)(
        (p->flag.CtrlMode == CTRL_MODE_SINGLE_LOOP) ||
        (p->flag.CtrlMode == CTRL_MODE_DUAL_LOOP));

    if ((p->flag.VinFeedforwardEnable == 0U) ||
        (p->flag.StateM != Run) ||
        (modeAllowed == 0U) ||
        (p->flag.InnerLoopMode != INNER_LOOP_PI) ||
        (p->adc.Vin <= p->ctr.VinFFMin) ||
        (p->ctr.V_Ref <= p->ctr.VRefFFMin) ||
        (p->adc.Vin >= p->ctr.V_Ref))
    {
        Vin_Feedforward_Reset(p);
        return 0.0f;
    }

    dutyCalculated = p->ctr.VinFFGain *
                     (1.0f - p->adc.Vin * p->ctr.VRefInv);

    p->ctr.DutyFF = Control_Clamp(
        dutyCalculated,
        0.0f,
        p->ctr.MAX_Duty);

    p->flag.VinFeedforwardActive =
        (p->ctr.DutyFF > 0.0f) ? 1U : 0U;

    return p->ctr.DutyFF;
}
```

### 5.4 输出电流前馈实时计算

输出电流前馈使用 `V_Ref`，且只对包含变量除法的原始量进行分频缓存：

```c
static float Iout_Feedforward_Compute(BoostController *p)
{
    float currentCalculated;

    if ((p->flag.IoutFeedforwardEnable == 0U) ||
        (p->flag.StateM != Run) ||
        (p->flag.CtrlMode != CTRL_MODE_DUAL_LOOP) ||
        (p->flag.OuterLoopMode != OUTER_LOOP_PI) ||
        (p->adc.Vin <= p->ctr.VinFFMin) ||
        (p->ctr.V_Ref <= p->ctr.VRefFFMin) ||
        (p->adc.Iout <= p->ctr.IoutFFMin))
    {
        Iout_Feedforward_Reset(p);
        return 0.0f;
    }

    if (p->ctr.IoutFFCounter == 0U)
    {
        currentCalculated = p->ctr.IoutFFGain *
                            p->ctr.V_Ref *
                            p->adc.Iout /
                            p->adc.Vin;

        p->ctr.IRefFF = Control_Clamp(
            currentCalculated,
            p->ctr.V_Loop.OutMin,
            p->ctr.V_Loop.OutMax);

        if (p->ctr.IoutFFDivider > 1U)
        {
            p->ctr.IoutFFCounter = p->ctr.IoutFFDivider - 1U;
        }
    }
    else
    {
        p->ctr.IoutFFCounter--;
    }

    p->flag.IoutFeedforwardActive =
        (p->ctr.IRefFF > 0.0f) ? 1U : 0U;

    return p->ctr.IRefFF;
}
```

如果工程最终不采用分频，令 `IoutFFDivider = 1U` 即可保持每次调用都更新。

---

## 6. 除法优化方案

### 6.1 删除 Blend 直接消除两次除法

旧代码两路 Blend 每次均计算：

```c
Ts / BlendTime
```

删除 Blend 后，这两次除法及其相关乘法、限幅和分支全部消失。

### 6.2 使用 `VRefInv` 消除输入电压前馈的实时除法

输入电压前馈的分母是参考值 `V_Ref`。在正常 `Run` 状态下，参考值通常已经稳定，因此不需要在每次 ADC 中断中计算：

```c
Vin / V_Ref
```

在控制结构体中新增：

```c
float VRefInv;
float VRefFFMin;
```

在 `V_Ref` 被设置或更新的非实时路径中统一调用：

```c
static void Feedforward_UpdateVRefCache(BoostController *p)
{
    if (p->ctr.V_Ref > p->ctr.VRefFFMin)
    {
        p->ctr.VRefInv = 1.0f / p->ctr.V_Ref;
    }
    else
    {
        p->ctr.VRefInv = 0.0f;
    }
}
```

调用时机必须覆盖：

- `Control_Init()` 设置初始 `V_Ref` 后；
- 软启动斜坡结束、进入 `Run` 前；
- 任何运行时修改 `V_Ref` 的接口；
- 模式切换导致 `V_Ref` 被重新赋值的位置。

不得只在初始化中计算一次，却允许其他代码修改 `V_Ref` 而不刷新缓存。

实时计算改为乘法：

```c
p->adc.Vin * p->ctr.VRefInv
```

这样输入电压前馈仍可在每个电流环周期更新，但不再执行变量浮点除法，不需要为了省除法而对它分频。

### 6.3 输出电流前馈只保留一次变量除法

输出电流前馈的分母是实时采样 `Vin`，不能像固定参考值一样永久预计算。第一阶段保留正确的快速浮点除法：

```c
IoutFFGain * V_Ref * Iout / Vin
```

不要简单写成：

```c
float VinInv = 1.0f / Vin;
```

然后宣称“已经消除除法”。计算倒数本身仍是一次变量除法，只有在同一次控制计算中被多处复用时才会减少总次数。

### 6.4 对输出电流前馈分频更新

输出电流前馈作用在电压外环电流参考上，不需要强制以 160 kHz 更新。建议新增：

```c
Uint16 IoutFFCounter;
Uint16 IoutFFDivider;
```

验证顺序：

| 阶段 | `IoutFFDivider` | 若每 PWM 周期调用一次时的更新频率 |
| --- | ---: | ---: |
| 等价性基线 | 1 | 160 kHz |
| 保守优化 | 4 | 40 kHz |
| 推荐测试值 | 8 | 20 kHz |

当前资料显示 ADC 自动触发仅启用 SEQ1，但部分代码注释又按每周期调用两次计算。Codex 必须先核对 `ADC_Init()`、ePWM SOC 配置和 GPIO 实测结果，再确认 Divider 对应的真实频率，不得只根据注释判断。

复位后第一次有效调用必须立即计算，不能等待完整分频周期；因此 Counter 复位值应为 0。

### 6.5 可选的常量乘积缓存

如果 `V_Ref` 和 `IoutFFGain` 仅在非实时路径变化，可进一步缓存：

```c
float IoutFFNumeratorGain;
```

更新方式：

```c
p->ctr.IoutFFNumeratorGain =
    p->ctr.IoutFFGain * p->ctr.V_Ref;
```

实时公式变为：

```c
currentCalculated =
    p->ctr.IoutFFNumeratorGain * p->adc.Iout / p->adc.Vin;
```

这不会减少除法次数，但可减少一次乘法。若 `IoutFFGain` 或 `V_Ref` 会被在线修改，必须与 `VRefInv` 一样同步刷新缓存。

### 6.6 快速浮点除法库

对于剩余的 `Iout / Vin`，继续使用工程已配置的快速浮点补充库。Codex 应检查：

1. `.map` 文件中 `FS$$DIV` 的归属库及成员；
2. `rts2800_fpu32_fast_supplement_coff.lib` 是否位于标准 RTS 库之前；
3. 修改前后真实 GPIO 执行时间；
4. 编译优化等级、RAM/Flash 执行位置是否一致。

快速库只降低单次除法成本；本方案通过删除 Blend、缓存 `1/V_Ref` 和分频输出电流前馈来减少除法执行次数。两者可以同时使用。

---

## 7. 初始化参数建议

在控制初始化中设置：

```c
p->ctr.VinFFGain       = 1.0f;
p->ctr.IoutFFGain      = 0.5f;
p->ctr.VinFFMin        = 20.0f;
p->ctr.VRefFFMin       = 30.0f;
p->ctr.IoutFFMin       = 0.1f;

p->ctr.DutyFF          = 0.0f;
p->ctr.IRefFF          = 0.0f;
p->ctr.DutyFeedback    = 0.0f;
p->ctr.IRefFeedback    = 0.0f;

p->ctr.IoutFFCounter   = 0U;
p->ctr.IoutFFDivider   = 1U;  /* 先做等价性验证，再测试 4 或 8 */
```

随后在 `V_Ref` 已经正确赋值后执行：

```c
Feedforward_UpdateVRefCache(p);
```

不要把 `IoutFFDivider == 0U` 的修正判断放在每次 ISR 中。应在初始化或参数设置接口中将非法的 0 修正为 1。

---

## 8. PI 限幅与抗饱和必须保留

虽然控制框图只画出了前馈与 PI 输出相加，代码仍需保留当前“为前馈预留输出空间”的动态限幅。

电压 PI 临时范围：

$$
[I_{min}-I_{ref,ff},\ I_{max}-I_{ref,ff}]
$$

电流 PI 临时范围：

$$
[D_{min}-D_{ff},\ D_{max}-D_{ff}]
$$

因此以下调用关系不得删除：

```c
p->ctr.IRefFeedback = PI_ComputeIncremental_AntiWindupLimited(
    &p->ctr.V_Loop,
    p->ctr.V_Ref,
    p->adc.Vout,
    p->ctr.V_Loop.OutMin - p->ctr.IRefFF,
    p->ctr.V_Loop.OutMax - p->ctr.IRefFF);
```

```c
p->ctr.DutyFeedback = PI_ComputeIncremental_AntiWindupLimited(
    &p->ctr.I_Loop,
    p->ctr.I_Ref,
    p->adc.IL,
    p->ctr.MIN_Duty - p->ctr.DutyFF,
    p->ctr.MAX_Duty - p->ctr.DutyFF);
```

叠加之后仍必须执行最终限幅。不要只依赖 PI 临时限幅。

---

## 9. Codex 实施步骤

### 阶段 A：阅读并建立基线

1. 阅读 `APP/function.c`、`APP/APP_Libraries/function.h`、`APP/adc.c`、控制初始化和状态机代码。
2. 搜索所有 Blend 变量及 `Feedforward_UpdateBlend()` 的引用。
3. 搜索所有对 `V_Ref`、`VinFFGain`、`IoutFFGain` 的赋值位置。
4. 确认 ADC 中断每个 PWM 周期实际执行一次还是两次。
5. 在当前编译配置下记录：
   - 完整 `adc_isr` 时间；
   - `Control_Loop_Compute()` 时间；
   - 两路前馈关闭、单独开启、同时开启时的时间。

### 阶段 B：只删除 Blend 并修正公式

1. 删除全部 Blend 成员、初始化、复位和函数。
2. 关闭前馈时直接清零，开启时直接输出完整前馈。
3. 把两路公式中的 `Vout` 改为 `V_Ref`。
4. 将 `IoutFFGain` 初始值改为控制框图中的 `0.5f`。
5. 暂时令 `IoutFFDivider = 1U`。
6. 编译并消除由删除成员造成的全部错误和警告。
7. 单独提交或记录这一阶段的修改，便于回退和对比。

### 阶段 C：消除输入前馈实时除法

1. 新增 `VRefInv` 和必要的参考值有效阈值。
2. 新增统一的 `Feedforward_UpdateVRefCache()`。
3. 覆盖所有可能修改 `V_Ref` 的路径。
4. 将 ISR 内的 `Vin / V_Ref` 改为 `Vin * VRefInv`。
5. 验证 30 V、45 V、60 V 输入下计算结果与直接公式一致。

### 阶段 D：输出电流前馈分频

1. 新增 `IoutFFCounter` 和 `IoutFFDivider`。
2. 只分频 `IRefFF` 的原始计算，不分频电流 PI。
3. 先以 Divider=1 做等价性验证。
4. 再依次测试 Divider=4、Divider=8。
5. 对比负载阶跃时的 `IRefFF`、`I_Ref`、`IL`、`Vout` 和 Duty。
6. 选择满足动态性能且计算时间最短的值。

### 阶段 E：验证快速除法和时序

1. 确认剩余除法调用使用快速补充库。
2. 用同一 GPIO、同一探头、同一编译配置复测执行时间。
3. 不要把 ADC 转换时间和 ISR 时间未经时序确认就简单相加。
4. 对照 SOC、ADCINT、ISR GPIO 和 PWM 更新时刻判断是否真正超期。

---

## 10. 禁止事项

Codex 不得在本任务中：

- 保留或重新引入任何 Blend、Ramp、渐变系数；
- 继续使用 `Vout` 代替框图中的 `V_Ref`；
- 修改控制框图中两路前馈的叠加位置；
- 删除前馈使能开关；
- 删除前馈有效性阈值和除零保护；
- 删除 PI 动态限幅和最终限幅；
- 降低整个电流环的计算频率；
- 未重新计算 `Ki_Ts` 就改变 PI 的实际执行周期；
- 未验证就使用查表、Newton-Raphson、定点 IQmath 或低精度倒数；
- 为优化前馈而大范围重构状态机、ADC、PWM 或无关控制算法；
- 修改 `MIN_Duty`、`MAX_Duty`、电流参考上下限或故障阈值；
- 因在线切换存在跳变而擅自恢复 Blend。

---

## 11. 验收清单

### 11.1 代码结构

- [ ] 工程中不再存在 `VinFFBlend`。
- [ ] 工程中不再存在 `IoutFFBlend`。
- [ ] 工程中不再存在 `VinFFBlendTime` 和 `IoutFFBlendTime`。
- [ ] 工程中不再存在 `Feedforward_UpdateBlend()`。
- [ ] 输入电压前馈公式使用 `Vin` 和 `V_Ref`。
- [ ] 输出电流前馈公式使用 `V_Ref`、`Iout` 和 `Vin`。
- [ ] `IoutFFGain` 初始值为 `0.5f`，或有明确实验依据的其他值。
- [ ] 前馈关闭后对应输出立即清零。
- [ ] 模式切换、软启动和故障恢复不会继承旧前馈缓存。

### 11.2 除法优化

- [ ] Blend 相关两次除法已完全删除。
- [ ] 输入电压前馈 ISR 中不存在 `Vin / V_Ref`。
- [ ] `VRefInv` 在 `V_Ref` 变化后必定刷新。
- [ ] 输出电流前馈每次更新最多只有一次变量除法。
- [ ] Divider=1 时第一次有效调用立即计算。
- [ ] Divider=4 或 8 时没有使用旧状态跨越模式切换。
- [ ] `.map` 文件能够确认剩余 `FS$$DIV` 的来源。

### 11.3 功能验证

- [ ] 30 V 输入、75 V 参考时，理想 `DutyFF` 约为 0.6（`VinFFGain=1`）。
- [ ] 45 V 输入、75 V 参考时，理想 `DutyFF` 约为 0.4。
- [ ] 60 V 输入、75 V 参考时，理想 `DutyFF` 约为 0.2。
- [ ] 输入电压阶跃时 `DutyFF` 方向正确。
- [ ] 负载增加时 `IRefFF` 增大，负载减小时 `IRefFF` 减小。
- [ ] 双环中 `I_Ref = IRefFeedback + IRefFF`。
- [ ] 电流 PI 中最终 Duty 为 `DutyFeedback + DutyFF`。
- [ ] 最终 `I_Ref` 和 Duty 均未越过原有限幅。
- [ ] 前馈打开和关闭时的瞬时跳变已在安全工况验证。

### 11.4 时序验证

- [ ] 修改前后使用相同编译优化等级。
- [ ] 修改前后代码运行区域一致。
- [ ] 分别测量完整 ISR 和 `Control_Loop_Compute()`。
- [ ] 记录两路前馈关闭、单开和同时开启的执行时间。
- [ ] 160 kHz 下 ISR 在下一次同源中断前完成并保留合理余量。
- [ ] ADC 转换和 CPU 运算的重叠关系已通过真实波形确认。

---

## 12. 理论除法数量变化

旧实现两路前馈同时有效时，每次控制调用最多包含：

| 来源 | 除法次数 |
| --- | ---: |
| `Vin / Vout` | 1 |
| `Vout * Iout / Vin` | 1 |
| `Ts / VinFFBlendTime` | 1 |
| `Ts / IoutFFBlendTime` | 1 |
| 合计 | 4 |

完成本方案后：

- Blend 两次除法完全删除；
- 输入电压前馈通过 `VRefInv` 不再执行实时除法；
- 输出电流前馈仅在分频更新点执行 1 次变量除法。

若 `IoutFFDivider = 8`，并且每 PWM 周期调用一次控制函数，则平均每周期除法次数为：

$$
N_{div,avg}=\frac{1}{8}=0.125
$$

相对于旧最坏路径的 4 次，平均除法执行次数理论上减少：

$$
1-\frac{0.125}{4}=96.875\%
$$

该比例只表示前馈模块中的除法次数变化，不等于整个 ISR 时间必然减少 96.875%。实际收益还取决于函数调用、分支、存储器等待、PI、ADC 处理和 PWM 更新等开销，必须以 GPIO 实测为准。

---

## 13. Codex 完成后必须给出的报告

Codex 完成修改后，必须说明：

1. 修改了哪些文件；
2. 删除了哪些 Blend 变量和函数；
3. 两路前馈公式如何与控制框图对应；
4. 新增了哪些缓存、计数器和阈值；
5. `VRefInv` 在哪些位置刷新；
6. `IoutFFDivider` 最终选择多少，实际更新频率是多少；
7. `.map` 中剩余除法函数来自哪个库；
8. 修改前后的 ISR 与 `Control_Loop_Compute()` 时间；
9. 30 V、45 V、60 V 输入下的 `DutyFF` 验证结果；
10. 输入电压阶跃和负载阶跃测试结果；
11. 前馈在线切换是否产生可接受的瞬时跳变；
12. 是否仍存在 160 kHz 周期超时风险。

---

## 14. 可直接交给 Codex 的任务说明

请以本文件为实施规范，先阅读当前工程中的 `APP/function.c`、`APP/APP_Libraries/function.h`、`APP/adc.c`、控制初始化和状态机代码，再修改前馈实现。

以控制框图为准：输出电流前馈为 `IoutFFGain * V_Ref * Iout / Vin`，初始系数为 `0.5f`，叠加到电压 PI 输出；输入电压前馈为 `VinFFGain * (1 - Vin / V_Ref)`，叠加到电流 PI 输出。完全删除 Blend 相关变量、函数、初始化、复位和渐变逻辑，不得以其他名字重新加入平滑系数。

先完成 Blend 删除和公式修正，再缓存 `1/V_Ref` 消除输入前馈实时除法，最后仅对输出电流前馈的变量除法进行独立分频。Divider 必须先用 1 做等价性验证，再测试 4 和 8。保持 PI 动态限幅、最终限幅、模式互斥、软启动和故障保护不变，不要重构无关代码。

每个阶段修改后均编译检查并实测时间。完成后按第 13 节输出修改报告，不要只说明“优化完成”。
