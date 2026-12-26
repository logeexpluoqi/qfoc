# QFOC

QFOC 是一个 C11 的 FOC 电机控制库。它把电流环里不随项目变化的那部分运算固定下来，采样、PWM、控制器和电机参数留给调用者。

**特点**

- 零依赖：只 include `stdint.h`、`stddef.h`，不链接 libm，不依赖 RTOS 和 HAL。
- 单精度：全程 `float`（`fp_t`），库内不出现 `double`。
- 可裁剪：按控制环分三层，只用其中一层也能跑。
- 硬件无关：三相电流、母线电压、电角度由调用者采样后传入，PWM 通过 `pwm_set()` 写出。
- 不持有控制器：电流环、速度环、位置环的算法都靠回调注入，框架不存 PID，也不存电机参数。
- 无动态分配：实例由调用者分配，`init` 拷贝配置后不再引用调用者的内存。
- 保护内置：过压、欠压、过流、I²t、超速、超程，快慢分离，故障锁存。
- ISR 友好：一个电流环周期只算一次 sin/cos 和一次 `1/vdc`，未饱和时不开方。

**设计思想**

- 边界画在固定运算上。变换系数、SVM、限幅、保护流程不随项目变化，收进库；采样、控制器、电机参数每个项目都不同，留在库外。换主控只改 `pwm_set()` 和采样，换电机只改回调和参数。
- 按控制环分层。`qfoc_core` 是数学原语，`qfoc_base` 是一次电流环，`qfoc` 再加外环、限值和错误锁存，上层只依赖下层的公开接口。
- 回调注入，实例带 `ctx`。库不碰外设，也不持有控制器状态，同一套代码靠 `ctx` 区分实例，可以同时跑多台电机。
- 配置和状态都是单向的。`init` 把 `ops`、`limits` 拷进实例，配置表可以写成 `const` 或栈上临时量；回调拿到的是 `const` 状态指针，只能读，改不到框架。
- 分层复用而不是复制。`qfoc` 内嵌 `qfoc_base`，用内部派发函数做错误门控和内置保护，不重复写一遍电流环。
- 保护快慢分离。过压、欠压、过流每周期查；速度、位置、I²t 按分频查；故障锁存，输出不会反复通断。

**边界**

| 库内 | 库外 |
|---|---|
| 坐标变换、SVM、线性区限幅 | 三相电流、母线电压、电角度采样 |
| 电流环的执行顺序 | 调用频率、中断与任务划分 |
| 母线电流估算 | PWM 通道映射、死区、栅极驱动占空比上限 |
| 内置保护、错误锁存 | 电流环/速度环/位置环的 PID |
| sin/cos、fmod、快速开方 | 电机参数、通信、状态机 |

**约定**

| 项 | 约定 |
|---|---|
| 角度 | 电角度，单位度。函数名带 `rad` 的按弧度处理 |
| 浮点 | `fp_t`，当前是 `float` |
| 占空比 | 归一化到 `[0, 1]`，由 `pwm_set()` 写进定时器 |
| 电流、电压 | A、V。`idc` 正值为电动，负值为回馈 |
| `pos`、`vel` | 单位由调用者定义，限值必须和反馈同单位 |
| 角度来源 | 库不推进角度、不估速、不积分位置，`edeg = mech_deg × PP` 由调用者算 |
| 故障 | `states.error` 锁存，须调用 `qfoc_error_clear()` 才恢复输出 |

---

## 目录

- [1. 设计](#1-设计)
- [2. 快速上手](#2-快速上手)
- [3. 电流环](#3-电流环)
- [4. 外环](#4-外环)
- [5. 保护与故障](#5-保护与故障)
- [6. 数学原理](#6-数学原理)
- [7. API 参考](#7-api-参考)
- [8. 默认行为与职责](#8-默认行为与职责)
- [9. 常见问题](#9-常见问题)

---

## 1. 设计

### 1.1 三层结构

![QFOC 三层结构](./qfoc_arch.svg)

自上而下是调用方向：每一层只解决一个问题，也只依赖下一层的公开接口。

| 层 | 设计目的 | 留给调用者 |
|---|---|---|
| `qfoc_core` | 把电压指令变成占空比。Clarke/Park、SVM、限幅都是纯函数，不碰外设，可以在 PC 上单独测试 | 变换、调制、全部控制逻辑 |
| `qfoc_base` | 把电流环的顺序固定下来：采样 → 变换 → 控制器 → 调制 → 输出，并给出母线电流估算 | `pwm_set()`、电流控制器 |
| `qfoc` | 在电流环外面加外环、限值和错误锁存，让整机故障行为可控 | 各环控制器、限值配置 |

所以可以只取其中一层：

| 场景 | 用哪层 | 你要写 |
|---|---|---|
| 自己写控制流程，只要变换和调制 | `qfoc_core` | 变换、调制、全部控制 |
| 转矩控制，不需要限值和锁存 | `qfoc_base` | `pwm_set()`、`cur_ctrl` |
| 转矩控制，要限值和错误锁存 | `qfoc` | `pwm_set()`、`cur_ctrl`、`limits` |
| 调速或定位 | `qfoc` | 各环回调、`limits` |

### 1.2 关键设计

| 设计 | 做法 | 代价和注意 |
|---|---|---|
| 回调注入 | 库不碰外设和控制器，全部通过 `QFocOps` 注入，每个实例一个 `ctx` | `ctx` 必须活得比实例久 |
| 状态只读 | `QFocBaseStates`、`QFocStates` 以 `const` 指针传给回调 | 不要缓存指针跨周期使用；不要按值拷贝 `QFoc` |
| 反馈滤波 | 可选 `lpf_iqd`，在 Clarke/Park 之后、控制器之前调用，带 `ctx`；返回非 0 时保留原始值 | 只有控制器使用的 `iq/id` 被滤波，保护使用未滤波的 `iq_raw/id_raw`；滤波状态放进 `ctx` 指向的实例结构体 |
| 配置拷贝 | `init` 拷贝 `ops` 和 `limits` | 运行中改限值要改 `foc.limits` 字段并关中断；换回调要重新 `init` |
| 分层复用 | `qfoc` 内嵌 `qfoc_base`，用内部派发函数做错误门控和内置保护 | 派发函数从 `QFocBase::ctx` 直接取到 `QFoc` 拥有者，用户上下文存在 `QFoc::ctx`；仍不要按值拷贝 `QFoc` |
| ISR 省运算 | 每周期一次 `qfoc_sincos()`、一次 `1/vdc`；限幅先比平方，饱和才开方；没有 libm、`atan2` 和扇区判断 | sin/cos 是 91 点表插值，误差约 4e-5，占空比分辨率下可忽略 |
| 故障锁存 | `states.error` 置位后封锁输出，直到 `qfoc_error_clear()` | 框架不持有 PID，清故障后是否复位积分由调用者决定 |

---

## 2. 快速上手

### 2.1 上电顺序

1. 初始化 PWM、ADC、母线采样、编码器。
2. 填 `QFocOps` 和 `QFocLimits`，调用 `qfoc_init()`。
3. 启动 PWM 和编码器。
4. 写入对齐电压：`qfoc_axis_align()` 只写一次 PWM，占空比会一直保持。保持 300–500 ms，然后重置编码器或电角度基准。
5. 启动电流环触发源（TIM → ADC 注入）。
6. 进主循环：外环、通信、故障处理。

第 5 步必须放在对齐之后。对齐和电流环中断都会写 PWM，先开中断会和电流环抢输出。

### 2.2 转矩模式最小示例

只配电流环，速度环、位置环、自定义保护都留空。

```c
#include "qfoc/qfoc.h"
#include "algo/tinypid.h"

typedef struct {
    QFoc foc;
    TinyPid pid_q;
    TinyPid pid_d;
} Axis;

static Axis g_axis;

/* pwm1_duty_set3()、adc_vdc()、encoder_get_edeg()、os_delay()、
   tim1_trigger_start() 都是板级接口，按实际工程替换 */

static void owner_pwm_set(fp_t a, fp_t b, fp_t c)
{
    /* 归一化占空比；这里按 EG2124 的上限钳到 0.999 */
    a = qfoc_clamp(a, 0.0f, 0.999f);
    b = qfoc_clamp(b, 0.0f, 0.999f);
    c = qfoc_clamp(c, 0.0f, 0.999f);

    pwm1_duty_set3((uint16_t)(a * 1000.0f),
                   (uint16_t)(b * 1000.0f),
                   (uint16_t)(c * 1000.0f));
}

static int owner_cur_ctrl(void *ctx, const QFocBaseStates *s, fp_t *vq, fp_t *vd)
{
    Axis *a = ctx;

    /* iq/id 已由框架算好，回调里只做控制 */
    *vq = pid_calc(&a->pid_q, s->iq_set - s->iq);
    *vd = pid_calc(&a->pid_d, s->id_set - s->id);
    return 0;
}

static const QFocOps ops = {
    .pwm_set  = owner_pwm_set,
    .cur_ctrl = owner_cur_ctrl,
    /* vel_ctrl、pos_ctrl、safety 留 NULL */
};

static const QFocLimits limits = {
    .iph_max = 10.0f,   /* 相电流峰值 10 A */
    .vdc_max = 28.0f,
    /* 其余字段为 0，对应检查关闭 */
};

void app_init(void)
{
    /* 28 V 母线，线性区上限 Vdc/sqrt(3) 约 16 V */
    pid_init(&g_axis.pid_q, 1.0f, 0.05f, 0.0f, 16.0f);
    pid_init(&g_axis.pid_d, 1.0f, 0.05f, 0.0f, 16.0f);
    qfoc_init(&g_axis.foc, &g_axis, &ops, &limits);

    pwm1_start();
    encoder_start();

    /* 对齐：d 轴 2 V，保持 500 ms，然后清编码器基准 */
    qfoc_axis_align(&g_axis.foc, adc_vdc(), 0.0f, 2.0f);
    os_delay(500);
    encoder_reset();

    /* 对齐完成后才能开电流环中断 */
    tim1_trigger_start();
}

/* ADC 注入完成中断 */
void adc_inject_cb_virtual(float ch1, float ch2, float ch3)
{
    float ia = (ch1 - 1.65f) * 10.0f;
    float ib = (ch2 - 1.65f) * 10.0f;
    float ic = (ch3 - 1.65f) * 10.0f;

    qfoc_iloop_update(&g_axis.foc, adc_vdc(), encoder_get_edeg(), ia, ib, ic);
}

void app_set_torque(fp_t iq)
{
    qfoc_iqd_set(&g_axis.foc, iq, 0.0f);
}
```

三点说明：

- `ctx` 传的是 `&g_axis`，回调里从 `ctx` 取自己的 PID。不要把 PID 写成全局变量，否则多电机实例会互相干扰。
- PID 输出限幅按母线电压设置。28 V 母线配 16 V 限幅，接近 `Vdc/√3`。用远大于实际可输出电压的固定限幅，积分会饱和，退饱和很慢。
- 电流采样、零漂标定、第三相重构都在 ISR 里完成，库不参与。两相采样时，占空比最高的那一相受开关噪声影响最大，可以用 `ia + ib + ic = 0` 重构。

### 2.3 同一段中断的三种写法

```c
/* qfoc_core：自己组织变换和调制 */
void isr(void)
{
    fp_t ialpha, ibeta, iq, id;
    fp_t vq, vd, va, vb, vc;
    fp_t sin_edeg, cos_edeg;

    qfoc_sincos(edeg, &sin_edeg, &cos_edeg);
    qfoc_clarke(ia, ib, ic, &ialpha, &ibeta);
    qfoc_park(ialpha, ibeta, sin_edeg, cos_edeg, &iq, &id);

    vq = owner_pi_q(iq_ref - iq);
    vd = owner_pi_d(id_ref - id);

    qfoc_svm_sincos(vdc, 1.0f / vdc, vq, vd, sin_edeg, cos_edeg, &va, &vb, &vc);
    owner_pwm_set(va, vb, vc);
}

/* qfoc_base：只写控制器，其余由框架串起来 */
void isr(void)
{
    qfoc_base_update(&foc, vdc, edeg, ia, ib, ic);
}

/* qfoc：外环、保护、错误锁存都由框架处理 */
void isr(void)
{
    qfoc_iloop_update(&foc, vdc, edeg, ia, ib, ic);
}
```

### 2.4 上电前检查表

| 项 | 检查 |
|---|---|
| `vdc` | 必须大于 0。掉电时先停输出，SVM 不会自己锁存 |
| `edeg` | 电角度 = 机械角 × 极对数；对齐后重置基准 |
| 电流采样 | 极性、零漂、量程；第三相用 `ia + ib + ic = 0` 重构 |
| PWM 上限 | 按栅极驱动设置。EG2124 不支持 100%，钳到 0.999 |
| `states.error` | 上电应为 `QFOC_ERROR_NONE`；跳闸后先清故障再开输出 |
| 调用顺序 | 外环先于电流环；中断和任务的抢占关系要满足这一点 |
| PID 限幅 | 接近 `Vdc/√3`，不要用远大于它的固定值 |

---

## 3. 电流环

### 3.1 一次调用做什么

`qfoc_base_update()` 的顺序固定：

| 步 | 动作 | 说明 |
|---|---|---|
| 1 | 写入 `ia/ib/ic` | 直接拷进 `states` |
| 2 | 算一次 `qfoc_sincos()` | Park 和 SVM 共用 |
| 3 | Clarke + Park | 得到 `iq_raw/id_raw`；配了 `lpf_iqd` 时用滤波结果生成送控制器的 `iq/id`，否则两者相同 |
| 4 | 写入 `vdc`，调用 `cur_ctrl()` | 返回非 0：本周期 `vq = vd = 0` |
| 5 | 算 `1/vdc`，调 `qfoc_svm_sincos()` | dq 圆限幅 → 逆 Park → 零序注入 → 占空比 |
| 6 | 用 SVM 输出的占空比算 `idc` | 每周期一次 |
| 7 | 调用 `safety()`（如果配了） | 返回非 0 或（`qfoc` 层）写入 `error`：本周期改零矢量 |
| 8 | 调用 `pwm_set()` | 框架里唯一写硬件的地方 |

顺序里有两处不能换：

- `idc` 必须在 `safety` 之前算，见 [3.3](#33-母线电流的时序)。
- `safety` 必须在 `pwm_set` 之前，否则跳闸晚一个周期才生效。

`vdc <= 0` 不会跳过 `cur_ctrl`。控制器仍会被调用，随后 SVM 把占空比置 0。要提前停，调用者在 ISR 入口自己判断。

`lpf_iqd` 在 Park 之后、`cur_ctrl` 之前调用，参数带 `ctx`。返回 0 用滤波值，非 0 保留原始值。滤波后的 `iq/id` 供控制器使用；保护读未滤波的 `iq_raw/id_raw`，不会因滤波延迟过流保护。

滤波器状态放在 `ctx` 指向的实例结构体里，多电机实例共用同一个回调也互不干扰。一阶低通可以这样写：

```c
/* Axis 结构体里保存 fp_t iq_lpf, id_lpf; */
static int owner_lpf_iqd(void *ctx, fp_t iq, fp_t id, fp_t *iq_f, fp_t *id_f)
{
    Axis *a = ctx;
    const fp_t alpha = 0.2f;      /* 新值权重，alpha 越小截止频率越低 */

    a->iq_lpf += alpha * (iq - a->iq_lpf);
    a->id_lpf += alpha * (id - a->id_lpf);
    *iq_f = a->iq_lpf;
    *id_f = a->id_lpf;
    return 0;
}
```

### 3.2 电流环状态 `QFocBaseStates`

回调拿到的是 `const` 指针，指向框架本周期刚更新的电流环状态。内容每个周期都会变，不要缓存指针跨周期使用。

| 字段 | 含义 | 何时可信 |
|---|---|---|
| `vdc` | 本周期母线电压 | 立即 |
| `ia/ib/ic` | 三相实测电流 | 立即 |
| `iq/id` | Clarke + Park 后的 d/q 电流；配了 `lpf_iqd` 时是供控制器使用的滤波值 | 立即 |
| `iq_raw/id_raw` | 未滤波的 d/q 电流；保护使用这组值 | 立即 |
| `idc` | 由占空比和相电流重构的母线电流 | 控制器里读到的是上一周期 |
| `iq_set/id_set` | d/q 电流给定 | 调用 `qfoc_base_iqd_set()` 或外环之后 |

`QFocStates::cur_states` 指向这份状态，所以外环回调里读 `states->cur_states->iq` 就能拿到电流环数据。

### 3.3 母线电流的时序

`idc` 必须在控制器之后、`safety` 之前算，顺序不能换。

`safety` 跳闸会把本周期输出改成零矢量。如果先让 `safety` 置零，再拿置零后的占空比算 `idc`，跳闸周期算出的 `idc` 就是 0；下一周期保护看不到超限，输出恢复，再下一周期又跳闸，保护变成隔周触发，平均输出还有一半，等于失效。用本周期、置零前的占空比，跳闸后 `idc` 仍然保持，保护才锁得住。

因此：

- 控制器里读到的 `idc` 晚一个周期，做前馈或软保护够用；
- `safety` 里读到的是本周期值，没有延迟。

公式见 [6.6](#66-母线电流重构)。

### 3.4 回调与返回值

| 回调 | 必需 | 返回非 0 的效果 |
|---|---|---|
| `pwm_set` | 是 | 无返回值。归一化占空比写进定时器 |
| `cur_ctrl` | 是 | 本周期 `vq/vd` 置零 |
| `lpf_iqd` | 否 | 返回非 0 时忽略滤波结果，保留原始 `iq/id`；保护始终使用 `iq_raw/id_raw` |
| `safety` | 否 | 本周期输出零矢量；`qfoc` 层回调写入 `error` 也按跳闸处理 |

`qfoc_base_init()` 要求 `pwm_set` 和 `cur_ctrl` 非空，否则返回 -1。

`qfoc_base` 不保存故障：`safety` 每个周期都会重新调用，条件消失就恢复输出。要锁存和错误码，用 `qfoc`。

`qfoc_base_update()` 的返回值来自 SVM：`vdc <= 0` 时返回 -1，否则返回 0。`safety` 跳闸不会改变 base 层返回值，只在当周期把电压置零。要看跳闸状态，请在回调里自己记录，或者改用 `qfoc` 层；`qfoc` 层在回调锁存 `error` 的调用上返回 -1。

---

## 4. 外环

### 4.1 级联结构

```mermaid
flowchart LR
    POSSET["pos_set"] --> POSCTRL["pos_ctrl"]
    POSCTRL -->|"vel_set"| VELCTRL["vel_ctrl"]
    VELCTRL -->|"iq_set"| CURCTRL["cur_ctrl"]
    CURCTRL -->|"vq, vd"| CORE["qfoc_core"]
    POS["pos"] --> POSCTRL
    VEL["vel"] --> VELCTRL
    CUR["iq, id"] --> CURCTRL
```

电流环产生转矩。表贴式 PMSM 在 `id = 0` 时：

$$
\tau = K_t i_q
$$

所以速度环的输出可以直接当 `iq_set`。位置环输出 `vel_set`，速度环再输出 `iq_set`。速度环只写 `iq_set`，不动 `id_set`；需要弱磁时用 `qfoc_iqd_set()` 单独设置 `id_set`。

三层可以从内到外逐层加：

| 应用 | 需要调用 |
|---|---|
| 转矩 | `qfoc_iqd_set()` + `qfoc_iloop_update()` |
| 调速 | 加 `qfoc_vloop_update()` |
| 定位 | 再加 `qfoc_ploop_update()`，位置环写 `vel_set`，仍由速度环产生 `iq_set` |

转矩模式和速度环不要同时用：速度环每周期会覆盖 `iq_set`。同理，配了 `pos_ctrl` 之后位置环每周期覆盖 `vel_set`，`qfoc_vel_set()` 就不再起作用。

### 4.2 外环状态 `QFocStates`

| 字段 | 含义 |
|---|---|
| `pos` / `vel` | 实测位置 / 速度，由 `qfoc_feedback_update()` 写入 |
| `pos_set` | 位置给定，`qfoc_pos_set()` |
| `vel_set` | 速度给定，`qfoc_vel_set()` 或位置环输出 |
| `cur_states` | 只读的电流环状态 |
| `error` | 锁存故障码，`QFOC_ERROR_NONE` 为正常 |

### 4.3 调用频率与顺序

| 函数 | 建议频率 | 放在哪 |
|---|---|---|
| `qfoc_iloop_update()` | 最高，如 10–20 kHz | PWM / ADC 中断 |
| `qfoc_vloop_update()` | 居中，如 1–2 kHz | 定时任务 |
| `qfoc_ploop_update()` | 最低，如 1 kHz | 定时任务 |
| `qfoc_feedback_update()` | 和外环同频 | 定时任务开头 |

外环先更新，电流环后执行：

```c
/* 正确 */
qfoc_feedback_update(&foc, pos, vel);
qfoc_ploop_update(&foc);        /* 写 vel_set */
qfoc_vloop_update(&foc);        /* 写 iq_set */
qfoc_iloop_update(&foc, ...);   /* 消费 iq_set */
```

```c
/* 错误：电流环先用上一周期的给定，速度环更新晚一拍生效 */
qfoc_iloop_update(&foc, ...);
qfoc_vloop_update(&foc);
```

电流环在中断、外环在任务时，抢占关系自动满足顺序。此时外环写 `iq_set` 要保证 float 写入是原子的，或者用临界区。

### 4.4 回调异常

| 回调 | 附加行为 |
|---|---|
| `cur_ctrl` | `error` 非零时不调用；返回非 0 或写入 `error` 都会封锁本周期输出；`qfoc_iloop_update()` 从跳闸周期起返回 -1，PWM 为零矢量 |
| `safety` | 为 NULL 时用内置保护；返回非 0 或写入 `error` 时锁存跳闸 |
| `vel_ctrl` | `error` 非零时不更新；为 NULL 时 `qfoc_vloop_update()` 返回 -1；返回非 0 时把 `iq_set` 清零并返回 -1，`id_set` 保持不变 |
| `pos_ctrl` | `error` 非零时不更新；为 NULL 时 `qfoc_ploop_update()` 返回 -1；返回非 0 时把 `vel_set` 清零并返回 -1 |

外环控制器返回非 0 时，框架不会沿用上一周期的旧给定，避免故障后继续加速。

---

## 5. 保护与故障

### 5.1 限值 `QFocLimits`

| 字段 | 含义 | 关闭方式 |
|---|---|---|
| `iph_max` | 相电流峰值上限，A | `<= 0` |
| `vdc_max` | 母线电压上限，V | `<= 0` |
| `vdc_low` | 母线电压下限，V | `<= 0` |
| `vel_max` | 速度上限 | `<= 0` |
| `pos_min` / `pos_max` | 位置范围 | `pos_min >= pos_max` |
| `i2t_window` | 热积累窗口，单位：控制周期数 | `0` |
| `i2t_max` | 窗口内平均 I² 上限，A² | `<= 0` |
| `safety_div` | 慢检查分频：`vdc`/`iph` 每周期查，`vel`/`pos`/I²t 判断每 N 次查 | 无（`0` 或 `1` 表示不分频，每周期执行） |

用 designated initializer 时，没写的字段一定是 0。0 表示关闭检查，不是“安全默认值”。只填两个字段时，其余保护是不生效的。

### 5.2 内置保护

`ops.safety` 为 NULL 时启用，只在 `qfoc` 层有；`qfoc_base` 不做限值检查。

| 频率 | 检查 | 错误码 |
|---|---|---|
| 每周期 | `vdc > vdc_max` | `QFOC_ERROR_OVER_VDC` |
| 每周期 | `vdc < vdc_low` | `QFOC_ERROR_VDC_LOW` |
| 每周期 | `iq_raw² + id_raw² > iph_max²` | `QFOC_ERROR_OVER_IPH` |
| 每 `safety_div` 次 | `abs(vel) > vel_max` | `QFOC_ERROR_OVER_VEL` |
| 每 `safety_div` 次 | `pos` 超出 `[pos_min, pos_max]` | `QFOC_ERROR_OVER_POS` |
| 每 `safety_div` 次评估 | 窗口平均 `iq_raw² + id_raw² > i2t_max` | `QFOC_ERROR_OVER_THERM` |

同一周期首个命中的错误码生效，后面的不覆盖。过压、欠压优先于过流，机械量和热保护排在后面。

过压、欠压、过流必须和电流环同频；速度、位置、热时间常数大，按分频查可以省 ISR 时间。I²t 的累加仍然每周期进行，`safety_div` 只推迟判断时刻，但窗口长度会向上取整到 `safety_div` 的整数倍，见 [5.3](#53-热积累-i2t)。

过流比较平方值，不在 ISR 里开方。保护看的是未滤波的 `iq_raw/id_raw` 和母线电压，不是电压指令，也不是控制器使用的滤波值。

`safety_div` 为 0 或 1 时全部每周期执行。

### 5.3 热积累 I2t

每个控制周期累加 `iq_raw² + id_raw²`（用未滤波电流，避免滤波延迟热保护），前提是 `i2t_max > 0` 且 `i2t_window > 0`。窗口满后，在慢检查点算平均值并和 `i2t_max` 比较，然后清零重新累加。

有效窗口长度：

$$
N = \left\lceil \frac{i2t\_window}{safety\_div} \right\rceil \times safety\_div,
\qquad t_{window} = N \cdot T_s
$$

`safety_div` 为 0 或 1 时就是 `i2t_window`。例如 20 kHz、窗口 40000、div 10，对应 2 s。窗口太短容易误触发，太长响应慢，按电机热时间常数选；建议把 `i2t_window` 取成 `safety_div` 的整数倍。

平均值判断避免单次采样误触发。改 `i2t_window` 或 `i2t_max` 时要手动清零 `foc.i2t_acc`、`foc.i2t_cnt`，否则旧窗口的数据会拿去和新阈值比较。

### 5.4 自定义保护

| 配置 | 行为 |
|---|---|
| `safety = NULL` | 用内置保护 |
| `safety = fn`，返回 0 且未写 `error` | 不跳闸 |
| `safety = fn`，返回非 0 或写入 `error` | 锁存跳闸。回调写了具体错误码就保留，没写记 `QFOC_ERROR_SAFETY` |

配了自己的 `safety` 后，内置检查完全不再执行。要保留内置检查，就在回调里自己查一遍。

`ctx` 是初始化时传入的用户上下文。下面用包含 `QFoc` 的实例结构体做示例：

```c
static int owner_safety(void *ctx, const QFocBaseStates *s)
{
    Axis *a = ctx;
    fp_t iph2 = s->iq_raw * s->iq_raw + s->id_raw * s->id_raw;

    if(a->foc.limits.iph_max > 0.0f &&
       iph2 > a->foc.limits.iph_max * a->foc.limits.iph_max) {
        a->foc.states.error = QFOC_ERROR_OVER_IPH;
        return -1;
    }
    if(s->vdc < 12.0f) {
        a->foc.states.error = QFOC_ERROR_VDC_LOW;
        return -1;
    }
    return 0;
}
```

对应的初始化：

```c
static const QFocOps ops = {
    .pwm_set  = owner_pwm_set,
    .cur_ctrl = owner_cur_ctrl,
    .safety   = owner_safety,
};

qfoc_init(&g_axis.foc, &g_axis, &ops, &limits);
```

回调里可以直接写 `a->foc.states.error`。派发函数在回调返回后检查：返回非 0 或 `error` 已非 `NONE` 都算跳闸；只有 `error` 仍为 `NONE` 时才写 `QFOC_ERROR_SAFETY`，所以回调写过的具体错误码不会被覆盖。

### 5.5 故障锁存

`states.error` 置位后：

| 位置 | 行为 |
|---|---|
| 电流环 | `qfoc_iloop_update()` 返回 -1，不调用 `cur_ctrl`，也不再刷新 PWM |
| PWM | 确保为零矢量：三相 0.5 占空比。电流环内跳闸当周期写入；外部任务写 `error` 或回调只写 `error` 时由封锁分支补写一次 0.5 零矢量（base 层直接调用时，`vdc <= 0` 跳闸写 0 占空比） |
| `safety` | 不再调用，跳闸状态保持 |
| 速度环 / 位置环 | 不更新，避免积分器在输出关闭时继续累积 |
| 对齐 | `qfoc_axis_align()` 返回 -1，不输出 |

输出不会周期性通断。故障在电流环回调内触发时，`qfoc_iloop_update()` 当次调用即返回 -1；从外部任务置位故障时，下一次电流环调用返回 -1 并写零矢量。判断故障请读 `foc->states.error`，不要只看返回值。

### 5.6 清除与恢复

```c
qfoc_error_clear(&foc);
```

清除 `states.error`，同时清零 I²t 窗口、慢检查计数器和 `output_off` 标志，避免清掉热故障后立刻再次触发。下一次电流环调用会重新输出 PWM。

这些字段电流环中断也在读写，从任务里调用要关中断或用临界区。

框架不持有 PID 状态。清故障后积分器是否复位由调用者决定。如果外部故障条件仍然存在，下一次检查会立刻重新跳闸。

### 5.7 运行中改限值

`limits` 是普通成员，直接改字段：

```c
foc.limits.iph_max = 15.0f;
```

注意事项：

- 改 `i2t_window` 或 `i2t_max` 时，手动把 `foc.i2t_acc`、`foc.i2t_cnt` 清零。
- 改 `safety_div` 不需要清计数器，计数到新值后自然生效。
- 改限值不会自动清 `error`。先放宽限值，再 `qfoc_error_clear()`。
- 写入不是原子的。电流环中断正在读 `limits` 时改字段，可能读到半新半旧的值。从任务里改要关中断或用临界区。
- `ops` 也是拷贝。运行中换回调要重新 `qfoc_init()`，这会清零状态和给定。

### 5.8 错误码

| 枚举 | 值 | 来源 |
|---|---|---|
| `QFOC_ERROR_NONE` | 0 | 正常 |
| `QFOC_ERROR_OVER_IPH` | -1 | 内置保护，过流 |
| `QFOC_ERROR_OVER_VDC` | -2 | 内置保护，过压 |
| `QFOC_ERROR_OVER_THERM` | -3 | 内置保护，I²t |
| `QFOC_ERROR_OVER_VEL` | -4 | 内置保护，超速 |
| `QFOC_ERROR_OVER_POS` | -5 | 内置保护，超程 |
| `QFOC_ERROR_PHASE` | -6 | 预留给用户 `safety` |
| `QFOC_ERROR_PARAM` | -7 | 预留给参数或配置错误 |
| `QFOC_ERROR_SAFETY` | -8 | 用户 `safety` 返回非 0 但没写码 |
| `QFOC_ERROR_VDC_LOW` | -9 | 内置保护，欠压 |

框架函数本身只返回 0 或 -1，具体故障看 `foc->states.error`。`QFOC_ERROR_PARAM` 目前框架不会主动写入，参数错误时函数直接返回 -1。

---

## 6. 数学原理

### 6.1 坐标系与电角度

电流环里用到三个坐标系：

| 坐标系 | 轴 | 特点 |
|---|---|---|
| $abc$ | 三相绕组轴，互差 $120^\circ$ | 实际采样量 |
| $\alpha\beta$ | $\alpha$ 与 a 轴重合，$\beta$ 超前 $90^\circ$ | 两相静止 |
| $dq$ | d 轴与转子磁链同向，q 轴超前 $90^\circ$ | 随转子旋转 |

$\alpha\beta$ 到 $dq$ 的旋转角是电角度 $\theta_e$。机械角度乘极对数得到电角度：

$$
\theta_e = \theta_m \cdot p
$$

库只接收 $\theta_e$，不乘极对数。极对数配错，电流会跟着错误的角度转，表现为转矩小、电流大、容易过流。

### 6.2 Clarke 变换

三线制下 $i_a + i_b + i_c = 0$，取两相就够，第三个方程是冗余的。

$$
\begin{bmatrix} i_\alpha \\ i_\beta \end{bmatrix}
= \frac{2}{3}
\begin{bmatrix}
1 & -\frac{1}{2} & -\frac{1}{2} \\[4pt]
0 & \frac{\sqrt{3}}{2} & -\frac{\sqrt{3}}{2}
\end{bmatrix}
\begin{bmatrix} i_a \\ i_b \\ i_c \end{bmatrix}
$$

系数 $\frac{2}{3}$ 是幅值不变型：变换后 $\alpha\beta$ 矢量的模等于相电流峰值。另一种约定是功率不变型，系数 $\sqrt{2/3}$，矢量模是幅值不变型的 $\sqrt{3/2}$ 倍。

框架全程用幅值不变型，有两处直接依赖这个约定：

| 用途 | 表达式 | 位置 |
|---|---|---|
| 相电流峰值（过流保护） | $\sqrt{i_d^2 + i_q^2}$ | `qfoc` 内置保护 |
| SVM 线性区上限 | $\frac{V_{dc}}{\sqrt{3}}$ | `qfoc_core` |

改成功率不变型的话，这两处必须同时改，电流保护和 SVM 限幅都要按 $\sqrt{3/2}$ 重新换算。

逆变换：

$$
i_a = i_\alpha,\qquad
i_b = -\frac{1}{2}i_\alpha + \frac{\sqrt{3}}{2}i_\beta,\qquad
i_c = -\frac{1}{2}i_\alpha - \frac{\sqrt{3}}{2}i_\beta
$$

### 6.3 Park 变换与 dq 电流

Park 把静止坐标系投到转子上：

$$
i_d = i_\alpha\cos\theta_e + i_\beta\sin\theta_e,\qquad
i_q = -i_\alpha\sin\theta_e + i_\beta\cos\theta_e
$$

若 $\alpha\beta$ 矢量的幅值为 $A$、角度为 $\varphi$，代入后：

$$
i_d = A\cos(\varphi - \theta_e),\qquad
i_q = A\sin(\varphi - \theta_e)
$$

当 $\varphi = \theta_e$ 时 $i_d = A$、$i_q = 0$，矢量落在 d 轴上。这就是“定向”的含义：励磁分量和转矩分量分开。

逆变换：

$$
i_\alpha = i_d\cos\theta_e - i_q\sin\theta_e,\qquad
i_\beta = i_d\sin\theta_e + i_q\cos\theta_e
$$

对 PMSM，$i_d$ 是励磁分量，$i_q$ 是转矩分量。转矩方程：

$$
\tau = \frac{3}{2}p\left[\psi i_q + (L_d - L_q)i_d i_q\right]
$$

表贴式电机 $L_d \approx L_q$，第二项为 0：

$$
\tau = \frac{3}{2}p\psi i_q = K_t i_q
$$

所以通常令 $i_d^* = 0$，用全部电流产生转矩。内置式电机 $L_d < L_q$，磁阻转矩项可以利用，常见做法是给一个负的 $i_d^*$。

dq 电压方程（以表贴式 $L_d = L_q = L_s$ 为例，$\omega_e = p\omega_m$）：

$$
v_d = R i_d + L_s\frac{\mathrm{d}i_d}{\mathrm{d}t} - \omega_e L_s i_q
$$

$$
v_q = R i_q + L_s\frac{\mathrm{d}i_q}{\mathrm{d}t}
      + \omega_e\left(L_s i_d + \psi\right)
$$

交叉项和反电动势是耦合项。库只负责把 $v_q/v_d$ 变成占空比；PI 怎么整定、要不要加解耦和反电动势前馈，都由 `cur_ctrl` 决定。低速可以只用 PI，高速或大电流时一般要加前馈，否则交叉耦合会让动态变差。

$\theta_e$ 由调用者传入，库不从 `pos` 推。`pos` 可能指转子轴，也可能指输出轴，换算关系随应用不同。

### 6.4 空间矢量调制

三相桥上下管互补，共 8 种开关状态：6 个非零矢量、2 个零矢量。非零矢量方向固定，幅值都是 $\frac{2}{3}V_{dc}$：

$$
V_k = \frac{2}{3}V_{dc}\,e^{jk\pi/3},\qquad k = 0,\ldots,5
$$

一个开关周期 $T_s$ 内，目标矢量用相邻两个非零矢量和零矢量按时间平均合成：

$$
V_{ref}T_s = V_kT_k + V_{k+1}T_{k+1} + V_0T_0,
\qquad T_k + T_{k+1} + T_0 = T_s
$$

设 $V_{ref}$ 的模为 $m$，在本扇区内偏离 $V_k$ 的角度为 $\theta \in [0^\circ, 60^\circ]$，解上面的方程：

$$
T_k = \frac{\sqrt{3}\,mT_s}{V_{dc}}\sin(60^\circ - \theta),\qquad
T_{k+1} = \frac{\sqrt{3}\,mT_s}{V_{dc}}\sin\theta,\qquad
T_0 = T_s - T_k - T_{k+1}
$$

六个矢量的端点连成正六边形，内切圆半径就是线性区上限：

$$
m_{\max} = \frac{2}{3}V_{dc}\cos 30^\circ = \frac{V_{dc}}{\sqrt{3}} \approx 0.577\,V_{dc}
$$

### 6.5 零序注入与限幅

实现上不查扇区，也不做反正切，用最小-最大零序注入。逆 Clarke 得到的三相电压满足 $v_a + v_b + v_c = 0$，线电压只取决于相间差值，所以给三相同时加一个共模电压不会改变电机看到的电压。取

$$
v_0 = -\frac{v_{\max} + v_{\min}}{2}
$$

占空比变成

$$
d_x = \frac{v_x + v_0}{V_{dc}} + \frac{1}{2},\qquad x \in \{a,b,c\}
$$

此时 $d_{\max} + d_{\min} = 1$，两个极值关于 0.5 对称，和七段式 SVPWM 的平均占空比一致。两种写法在线性区输出相同。

注入的 $v_0$ 只含 3 的倍数次谐波（triplen），不产生线电压畸变，只改变各相相对母线负端的电位。

线性区上限也可以用占空比推。要求每个相电压不超过 $\frac{V_{dc}}{2}$。对幅值为 $A$ 的对称三相电压，$v_{\max} - v_{\min}$ 最大为 $\sqrt{3}A$，居中后极值是它的一半：

$$
\frac{\sqrt{3}A}{2} \le \frac{V_{dc}}{2}
\quad\Longrightarrow\quad
A \le \frac{V_{dc}}{\sqrt{3}}
$$

比正弦 PWM 的 $A \le \frac{V_{dc}}{2}$ 高 $2/\sqrt{3} \approx 1.155$，也就是 15.5%。这就是零序注入带来的电压利用率提升。

实现上有三处取舍：

- 限幅放在逆 Park 之前。Park 是纯旋转，不改变模长，在 $dq$ 里限幅和 $\alpha\beta$ 里等价，提前做可以省掉在 $\alpha\beta$ 里算模长和角度。
- 限幅用圆，不用六边形。圆限幅简单，任意角度下最大输出一致；代价是六边形顶点方向约 15.5% 的瞬时电压余量用不到。那块属于过调制区，框架不支持。
- $V_{dc} \le 0$ 直接输出零。三相占空比置 0，返回 -1，不会产生 NaN。`qfoc_core_update()` 仍会调用 `pwm_set()`，所以硬件看到的是 0 占空比，不是保持旧值。

### 6.6 母线电流重构

记 $d_x$ 为 SVM 本周期输出的归一化占空比（已限幅，库用它写 PWM），$i_x$ 为该相电流。母线负端为参考，桥臂平均电压是 $d_xV_{dc}$；星形中性点浮空，电压为三相平均：

$$
\bar d = \frac{1}{3}\sum_x d_x,\qquad V_n = V_{dc}\bar d
$$

相电压：

$$
v_x = V_{dc}\left(d_x - \bar d\right)
$$

输入功率等于三相功率之和：

$$
P = \sum_x v_x i_x
  = V_{dc}\sum_x d_x i_x - V_{dc}\bar d\underbrace{\sum_x i_x}_{0}
  = V_{dc}\sum_x d_x i_x
$$

因此

$$
i_{dc} = \frac{P}{V_{dc}} = \sum_x d_x i_x
       = \sum_x \left(d_x - \frac{1}{2}\right) i_x
$$

最后一个等号用了 $\sum i_x = 0$。两种写法等价，代码里用后者，因为 $(d_x - 0.5)$ 就是相对 0.5 的偏差，物理意义清楚。

几点说明：

- $d_x$ 是限幅后的实际占空比，所以电压指令饱和时估算仍然成立。
- 只用乘法和加法，不需要除法或开方。
- 正值为电动，负值为回馈。判断阈值时取绝对值。
- 前提是逆变器无损，未计入开关损耗和死区。

### 6.7 三角函数与平方根

不链接 libm。

sin/cos 用一张 0–90° 的 91 点表，1° 分辨率，线性插值。先把角度归一到 $[0^\circ, 360^\circ)$，再折到 $[0^\circ, 90^\circ]$：

$$
\sin(180^\circ - x) = \sin x,\qquad
\sin(x - 180^\circ) = -\sin x
$$

$\cos x$ 直接算 $\sin(x + 90^\circ)$。`qfoc_sincos()` 一次归一化同时算出 sin 和 cos，电流环用它避免算两遍。

插值误差上界：

$$
\frac{h^2}{8}\max|f''|,\qquad h = \frac{\pi}{180}
$$

$\max|f''| = 1$，算下来约 $3.8\times10^{-5}$，对占空比分辨率可以忽略。

SVM 限幅需要矢量模长，用快速平方根倒数：魔数 `0x5f3504f3` 求初值，两次牛顿迭代，相对误差约 $1.2\times10^{-5}$。输入小于等于 0 时直接返回 0，避免除零和 NaN。

`fmod` 也是自实现的：$x - \operatorname{trunc}(x/y)\cdot y$，和 C 的 `fmod` 一样保留被除数的符号。商超出 `int32_t` 范围时，float 已经没有小数位，截断是恒等操作，直接相减即可；$y = 0$ 时返回 $x$。内部用于角度归一化，也通过 `qfoc_fmod()` 对外提供。

`qfoc_sin()`、`qfoc_cos()`、`qfoc_sincos()` 和坐标变换默认接收度，减少调用点的换算；`qfoc_rad_norm()` 等弧度辅助函数单独按弧度处理。

---

## 7. API 参考

### 7.1 `qfoc_core`

| 函数 | 说明 |
|---|---|
| `qfoc_core_init(core, pwm_set)` | 初始化，保存 `pwm_set` |
| `qfoc_core_update(core, vdc, edeg)` | 按 `core->vq/vd` 逆 Park + SVM + `pwm_set()`，并更新 `core->vdc/edeg` |
| `qfoc_core_vqd_set(core, vq, vd)` | 只保存电压指令，下一次 `update` 才输出 |
| `qfoc_core_axis_align(core, vdc, edeg, vd)` | 对齐，强制 `vq = 0` |
| `qfoc_svm(vdc, vq, vd, edeg, &va, &vb, &vc)` | 单独调用 SVM，内部算 sin/cos 和 `1/vdc` |
| `qfoc_svm_sincos(vdc, inv_vdc, vq, vd, sin, cos, &va, &vb, &vc)` | 复用调用方已算好的 sin/cos 和 `1/vdc` |
| `qfoc_clarke` / `qfoc_iclarke` | 三相 ↔ αβ |
| `qfoc_park` / `qfoc_ipark` | αβ ↔ dq；dq 分量的顺序是 `(q, d)`；Park 变换由调用方传入 `sin(edeg)`、`cos(edeg)`，避免重复计算 |
| `qfoc_sincos(edeg, &sin, &cos)` | 一次归一化同时算 sin/cos |
| `qfoc_sin` / `qfoc_cos` | 查表 sin/cos，单位度 |
| `qfoc_deg_norm` / `qfoc_rad_norm` | 角度归一化到 `[0, 360)` / `[0, 2π)` |
| `qfoc_deg2rad` / `qfoc_rad2deg` | 度 ↔ 弧度 |
| `qfoc_abs` / `qfoc_clamp` / `qfoc_fmod` | 绝对值、限幅、取余 |

说明：

- `qfoc_svm_sincos()` 的 `inv_vdc` 必须等于 `1.0f / vdc`；库只校验 `vdc` 和 `inv_vdc` 均大于 0，不校验两者数值关系。
- Clarke/Park 及逆变换是 `qfoc_core.h` 中的 `static inline` 函数，不做空指针检查；SVM 和 `qfoc_sincos` 会检查输出指针。
- `qfoc_park()` / `qfoc_ipark()` 由调用方传入 `sin(edeg)`、`cos(edeg)`，同一周期可复用给 `qfoc_svm_sincos()`，避免重复调用 `qfoc_sincos()`。
- `qfoc_core_update()` 是独立使用 `qfoc_core` 时的入口。`qfoc_base` 为了复用 sin/cos，直接调 `qfoc_svm_sincos()`，不经过它。

### 7.2 `qfoc_base`

| 函数 | 说明 |
|---|---|
| `qfoc_base_init(foc, ctx, ops)` | 初始化，拷贝 `ops` |
| `qfoc_base_update(foc, vdc, edeg, ia, ib, ic)` | 一次完整电流环 |
| `qfoc_base_iqd_set(foc, iq_ref, id_ref)` | 设置电流给定 |

`qfoc_base_init()` 要求 `ops`、`ops->pwm_set`、`ops->cur_ctrl` 都非空。

### 7.3 `qfoc`

| 函数 | 说明 |
|---|---|
| `qfoc_init(foc, ctx, ops, limits)` | 初始化，拷贝 `ops` 和 `limits`，`limits` 可为 NULL |
| `qfoc_feedback_update(foc, pos, vel)` | 更新外环反馈 |
| `qfoc_pos_set` / `qfoc_vel_set` / `qfoc_iqd_set` | 设置各级给定 |
| `qfoc_ploop_update` / `qfoc_vloop_update` | 位置环 / 速度环 |
| `qfoc_iloop_update(foc, vdc, edeg, ia, ib, ic)` | 电流环，放中断 |
| `qfoc_axis_align(foc, vdc, edeg, vd)` | 转子对齐 |
| `qfoc_error_clear(foc)` | 清除锁存错误和 I²t 窗口 |

`qfoc_init()` 要求 `foc`、`ops`、`ops->pwm_set`、`ops->cur_ctrl` 非空。

### 7.4 结构体

| 结构体 | 主要成员 | 说明 |
|---|---|---|
| `QFocCore` | `vdc`、`edeg`、`vq`、`vd`、`pwm_set` | 独立使用 core 时的状态 |
| `QFocBaseOps` | `pwm_set`、`cur_ctrl`、`lpf_iqd`、`safety` | `qfoc_base` 的回调表 |
| `QFocBase` | `ops`、`core`、`states`、`ctx` | 电流环实例 |
| `QFocBaseStates` | `vdc`、`ia/ib/ic`、`iq/id`、`iq_raw/id_raw`、`idc`、`iq_set/id_set` | 电流环只读状态 |
| `QFocOps` | `pwm_set`、`cur_ctrl`、`lpf_iqd`、`vel_ctrl`、`pos_ctrl`、`safety` | `qfoc` 的回调表 |
| `QFocStates` | `pos`、`vel`、`pos_set`、`vel_set`、`cur_states`、`error` | 外环状态与锁存错误 |
| `QFocLimits` | `iph_max`、`vdc_max`、`vdc_low`、`vel_max`、`pos_min/pos_max`、`i2t_window`、`i2t_max`、`safety_div` | 限值表，见 [5.1](#51-限值-qfoclimits) |
| `QFoc` | `cur_loop`、`states`、`limits`、`ops`、`ctx`、`i2t_acc`、`i2t_cnt`、`safety_cnt`、`output_off` | 完整控制器 |
| `QFocMotor` | `PP`、`GR`、`Jm`、`Kt`、`Ke`、`Ls`、`Rs`、`psi` | 给回调用的参数表，库不存储 |

`QFocMotor` 只是类型定义，框架不读也不保存。通常把它放进 `ctx` 指向的实例结构体里，回调按需使用。

### 7.5 返回值约定

- 大多数函数返回 0 成功、-1 失败。
- `qfoc_base_update()` 的返回值来自 SVM：`vdc <= 0` 时 -1，否则 0。`safety` 跳闸不改变 base 层返回值。
- `qfoc_iloop_update()` 在进入时发现 `error` 已锁存返回 -1；本次调用中回调锁存 `error` 时也返回 -1，并保证本周期输出零矢量。
- 外环在回调缺失、`error` 锁存或回调返回非 0 时返回 -1；回调失败时还会把对应的给定清零。
- 具体故障码只写在 `foc->states.error`，函数返回值不带错误码。

### 7.6 内存与生命周期

- 无动态分配。实例、PID、采样缓冲区都由调用者分配。
- `qfoc_init()` 拷贝 `ops` 和 `limits`，但不拷贝 `ctx` 指向的内容；`ctx` 必须活得比实例久。
- 不要按值拷贝 `QFoc`。`QFocStates::cur_states` 指向实例内部的 `cur_loop.states`，拷贝后指针仍指向原对象。
- 不要缓存回调里的 `states` 指针，只在本次调用内使用。
- 重新 `qfoc_init()` 会清零状态、给定、I²t 和错误。

---

## 8. 默认行为与职责

### 8.1 默认行为

| 情况 | 结果 |
|---|---|
| `qfoc_init()` 之后 | `states.error = NONE`，所有状态和给定为 0，I²t 累加器清零 |
| 还没调 `qfoc_iloop_update()` / `qfoc_axis_align()` | 框架不调用 `pwm_set()`，PWM 由硬件上电状态决定 |
| `limits == NULL` | 内置限值全关，用户 `safety` 不受影响 |
| `ops.safety == NULL` | 用内置保护；配了 `safety` 就完全替换内置检查 |
| `vel_ctrl` / `pos_ctrl` 为 NULL | 对应的 `*_update()` 返回 -1，电流环不受影响 |
| 故障锁存后 | 电流环返回 -1，写一次零矢量后不再刷新 PWM；外环不更新 |
| `vdc <= 0` | SVM 输出 0 占空比并返回 -1，`pwm_set()` 仍会被调用；`qfoc` 层若因此锁存故障（如欠压保护），会按故障路径写 0.5 零矢量 |
| `qfoc_axis_align()` | 直接驱动 core，不走电流环和限值检查；`error` 锁存时返回 -1，`vdc <= 0` 时写 0 占空比并返回 -1 |
| 没调 `qfoc_feedback_update()` | `pos/vel` 保持 0；速度保护不会触发，位置保护是否触发取决于范围是否包含 0 |
| 故障期间调 `qfoc_iqd_set()` | 给定会写入，但输出被封锁，清错误后生效 |

### 8.2 调用者职责

框架不管这些：

- 电流采样和标定（量程、极性、零漂、第三相重构）；
- 电角度计算和基准重置；
- 各环的调用频率和顺序；
- PID 参数整定、限幅、抗积分饱和；
- iq/id 滤波器的参数和状态；
- dq 解耦和反电动势前馈；
- PWM 通道映射、死区、栅极驱动占空比上限。

---

## 9. 常见问题

| 现象 | 原因 | 处理 |
|---|---|---|
| 电流采样噪声大，`iq/id` 抖动 | 没有滤波 | 配 `lpf_iqd`；保护使用未滤波的 `iq_raw/id_raw`，不受滤波影响 |
| 电机不转，外环也没输出 | `error` 已置位，输出停在零矢量 | 读 `foc->states.error`，排除故障后 `qfoc_error_clear()` |
| PWM 异常或啸叫 | `vdc` 为 0 或负值，SVM 拒绝输出 | 保证 `vdc > 0`；掉电时先停输出 |
| 速度环慢一个周期 | 电流环比速度环先调用 | 调整顺序，见 [4.3](#43-调用频率与顺序) |
| 转矩小、电流大、易过流 | 极对数配错，`edeg` 与实际转子角度不符 | 检查 `edeg = mech_deg * PP` |
| 高速时电流环振荡 | 只用了 PI，没有解耦和反电动势前馈 | 加前馈，或降低带宽 |
| 电流阶跃退饱和很慢 | PID 输出限幅远大于 `Vdc/√3` | 限幅按母线电压设置，配合抗积分饱和 |
| `idc` 和实测母线电流对不上 | 由占空比重构，未计入开关损耗和死区 | 正常误差，保护阈值留裕量 |
| 多电机互相干扰 | PID 状态用了全局变量 | 用 `ctx` 给每个实例存独立状态 |
| `qfoc_init()` 返回 -1 | `foc`、`ops`、`pwm_set` 或 `cur_ctrl` 是 NULL | 补齐必需参数和回调 |
| 改了配置没生效 | 改的是传入的 `ops`/`limits` 副本，init 时已拷贝 | 重新 init；限值也可直接改 `foc.limits` 字段（注意关中断） |
| 对齐后角度还是不对 | `qfoc_axis_align()` 不保存角度偏移 | 对齐后重置编码器或电角度基准 |
| 对齐没反应 | `vd` 太小、`error` 已置位，或 `vdc <= 0` | 检查调用参数和返回值 |
| 超速/超程保护不触发 | 没调 `qfoc_feedback_update()`，或单位不一致 | 每周期更新反馈，限值和反馈同单位 |
| 清故障后立刻又跳闸 | 外部故障条件还在，或 I²t 窗口没清 | 排除故障；`qfoc_error_clear()` 会清窗口 |
| 加了自己的 `safety` 后过压不保护 | 自定义回调完全替换了内置检查 | 在回调里补上需要的检查 |

---

## 文件结构

```text
App/qfoc/
├── QFOC.md          本文
├── qfoc_core.h/c    第一层：数学原语、内联变换、SVM 与 core 驱动
├── qfoc_base.h/c    第二层：最小电流环
└── qfoc.h/c         第三层：完整控制器
```
