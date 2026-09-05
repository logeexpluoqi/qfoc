# QFOC

QFOC 是一个面向嵌入式系统的轻量级永磁同步电机（PMSM）FOC（Field
Oriented Control，磁场定向控制）算法库。库只负责控制算法和数值计算，不直接
操作 ADC、编码器、PWM 定时器、功率驱动器或 MCU 外设；这些硬件适配工作由用户
在自己的工程中完成。

## 1. 库的组成

| 文件 | 功能 |
| --- | --- |
| `qfoc.c/.h` | FOC 状态管理、Clarke/Park 变换、dq 电压控制、六扇区 SVPWM、开环/电流环/速度环/位置环接口和保护限制 |
| `tinypid.c/.h` | 增量式（速度式）PID 控制器 |
| `hpf_1st.c/.h` | 一阶高通 IIR 滤波器 |
| `lpf.c/.h` | 滑动平均滤波器和一阶低通 IIR 滤波器 |
| `maf.c/.h` | 另一套滑动平均滤波器接口 |
| `notch.c/.h` | 二阶 IIR 陷波滤波器 |
| `qwave.c/.h` | 正弦、方波、三角波、锯齿波和随机波发生器 |

库中的浮点类型默认为 `float`。`qfoc.h` 和 `tinypid.h` 允许在包含头文件前
定义 `fp_t`，以便在目标平台替换为其他浮点类型；滤波器中部分接口固定使用
`float` 或 `qfp_t`，使用时应注意类型一致性。

## 2. FOC 原理和算法流程

FOC 的目标是把三相交流量变换到随转子磁场旋转的 d-q 坐标系，使 d 轴主要
控制磁链、q 轴主要控制转矩。一次控制周期的主要计算流程如下：

```text
三相电流 ia, ib, ic
		|
		v
Clarke 变换 -> alpha, beta
		|
		v       电角度 edegree
Park 变换 -> id, iq
		|
		v
电流控制器（由用户通过回调提供） -> vd, vq
		|
		v
反 Park 变换 -> alpha, beta 电压
		|
		v       母线电压 vbus
六扇区 SVPWM -> ta, tb, tc -> PWM 比较值 pwma, pwmb, pwmc
```

### 2.1 Clarke 变换

库使用幅值不变形式（在三相和为零时）：

$$
\alpha = \frac{2}{3}\left(i_a - \frac{i_b+i_c}{2}\right),
\qquad
\beta = \frac{2}{3}\frac{\sqrt{3}}{2}(i_b-i_c)
$$

### 2.2 Park 变换

电角度 `edegree` 以度为单位，库内部使用 1 度查表并线性插值的正弦函数，
避免在控制周期中调用较重的三角函数：

$$
i_q = \beta\cos\theta - \alpha\sin\theta,
\qquad
i_d = \alpha\cos\theta + \beta\sin\theta
$$

反变换将控制器输出的 `vq`、`vd` 变回静止坐标系。电角度通常由机械角度
和极对数换算得到：

$$
	heta_e = N_p\theta_m + \theta_{offset}
$$

实际项目必须根据编码器安装方向和电机相序校正方向及偏置。

### 2.3 电流环和 SVPWM

`qfoc_iloop_exec()` 负责执行已注册的电流环回调，并将回调产生的 dq 电压
送入 SVPWM。回调通过 `QFocOutput` 返回 `vq`、`vd` 等控制结果；因此 PID
参数、解耦补偿和具体电机模型可以由应用层决定。

SVPWM 的步骤是：

1. 将 `vd`、`vq` 按母线电压归一化，并限制在电压范围内。
2. 反 Park 变换得到 alpha-beta 电压矢量。
3. 根据矢量位置判断六个扇区，计算相邻有效矢量作用时间和零矢量时间。
4. 生成范围为 `[0, 1]` 的 `ta`、`tb`、`tc`，再换算为 `[0, pwm_max]` 的三相比较值。

当母线电压无效或计算失败时，输出 PWM 会被清零。`qfoc_compel_exec()` 可以
绕过 QFoc 状态机，直接测试这条 dq 电压到 PWM 的路径。

### 2.4 速度环、位置环和限制

库提供 `qfoc_vloop_exec()` 和 `qfoc_ploop_exec()` 执行外环。典型级联关系为：

```text
位置给定 -> 位置环 -> 速度给定 -> 速度环 -> iq/id 给定 -> 电流环 -> SVPWM
```

`QFoc` 中保存了相电流、速度、位置、母线电压、功率和连续电流累计量，
可用于相电流、速度、位置、母线电压、平均功率以及 I²t/连续电流限制。超过
限制时应由应用层检查返回值和 `foc->err`，并关闭功率级。库不替代硬件过流、
过压、欠压和驱动器故障保护。

## 3. 基本使用方法

### 3.1 编译

将需要的 `.c` 文件加入工程即可。最小 FOC 工程通常至少包含 `qfoc.c`；
如果使用库内 PID，再加入 `tinypid.c`。数学运算使用 `expf`、`sqrtf` 等函数
的模块需要链接数学库：

```bash
cc -std=c99 -O2 -Wall -Wextra -o demo \
  qfoc.c tinypid.c demo.c -lm
```

在裸机工程中可按工具链情况提供对应的数学函数实现。库不要求操作系统，也不
要求动态内存；滑动平均滤波器的窗口由调用者提供。

### 3.2 初始化

先填写电机参数，再初始化 QFoc。以下示例只展示调用顺序，参数单位须与实际
系统保持一致：

```c
#include "qfoc.h"

static QFoc foc;
static QFocMotor motor = {
	.gear_ratio = 1.0f,
	.poles_pairs = 7,
	.rated_current = 2.0f,
	.rated_voltage = 24.0f,
	.kt = 0.05f,
};

void control_init(void)
{
	int rc = qfoc_init(&foc, &motor,
					   10,       /* 每隔多少次电流环计算限制量 */
					   1000,     /* PWM 最大比较值 */
					   24.0f,    /* 最大母线电压 */
					   2.0f,     /* 连续电流限制 */
					   48.0f,    /* 平均功率限制 */
					   3.0f,     /* 相电流限制 */
					   3000.0f,  /* 速度限制，度/秒 */
					   360.0f,   /* 位置上限，度 */
					   -360.0f); /* 位置下限，度 */
	if (rc != 0) {
		/* 参数错误：禁止使能功率级 */
	}
}
```

`QFocMotor` 的 `gear_ratio`、`poles_pairs`、`rated_current`、`rated_voltage`
和 `kt` 必须为有效正值；`phase_cur_max` 也必须大于零，否则初始化失败。
初始化后调用 `qfoc_controller_set()` 注册电流、速度和位置控制器。未使用的
外环可以传入 `NULL`，但电流环回调应按实际运行模式正确配置。

### 3.3 在定时中断中运行

建议在固定周期的控制中断中执行以下顺序：

```c
void control_tick(void)
{
	uint16_t pwm_a, pwm_b, pwm_c;

	qfoc_vbus_update(&foc, read_vbus());
	qfoc_iabc_update(&foc, read_ia(), read_ib(), read_ic());
	qfoc_vel_update(&foc, read_velocity_deg_s());
	qfoc_epos_update(&foc, read_encoder_position_deg());

	/* 选择一种给定方式 */
	qfoc_iref_set(&foc, iq_reference, id_reference);
	/* 或者使用 qfoc_vref_set() / qfoc_pref_set() */

	if (qfoc_iloop_exec(&foc, &pwm_a, &pwm_b, &pwm_c) == 0) {
		pwm_write_phase_a(pwm_a);
		pwm_write_phase_b(pwm_b);
		pwm_write_phase_c(pwm_c);
	} else {
		pwm_disable();
	}
}
```

使能前应完成驱动器、采样和编码器初始化，并在确认母线和传感器数据有效后
调用：

```c
qfoc_ena(&foc, QFOC_ENABLE);
```

停机、故障或传感器异常时调用禁用接口并将 PWM 置于硬件安全状态。开环测试
使用 `qfoc_oloop_exec()`；电机换相前可使用 `qfoc_axis_align()` 做轴对齐。

### 3.4 控制器回调

应用层控制器类型为：

```c
typedef QFocErrCode (*QFocController)(const QFoc *foc,
									  QFocOutput *output);
```

回调应读取 `foc` 中的反馈值和参考值，计算输出并写入 `QFocOutput`。常见的
电流环是对 `iqref - iq` 和 `idref - id` 各使用一个 PID，得到 `vq` 和 `vd`。
`tinypid` 使用增量式 PID：

$$
\Delta u_k=k_p(e_k-e_{k-1})+k_i e_k+
k_d(e_k-2e_{k-1}+e_{k-2}),
\qquad u_k=\operatorname{clamp}(u_{k-1}+\Delta u_k)
$$

输出限制 `[-olim, olim]` 同时限制累积状态，提供基本的抗积分饱和能力。

## 4. 辅助模块

### PID

```c
TinyPid pid;
pid_init(&pid, kp, ki, kd, output_limit);
control = pid_calc(&pid, setpoint - feedback);
```

调用 `pid_reset()` 可清除历史状态；参数修改使用 `pid_gain_set()`。PID 的
系数是离散控制器系数，采样周期改变时应重新整定。

### 滤波器

- `hpf_1st_*`：一阶高通，适合去除慢变化直流分量。
- `lpf_iir1_*`：一阶低通，使用 `fs` 和 `fc` 计算 IIR 系数。
- `lpf_maf_*`、`maf_*`：滑动平均，初始化时由调用者提供窗口数组。
- `notch_biquad_*`：二阶陷波，参数为采样频率 `fs`、中心频率 `fc`、-3 dB 带宽
  `width` 和深度 `depth`。`depth=0` 为中心频率完全陷波，`depth=1` 接近直通。

所有滤波器都应在初始化后每个采样点调用一次；修改截止频率或参数后，根据
对应接口的行为重新设置或复位历史状态。

### 波形发生器

```c
QWaveGen gen;
qwave_init(&gen, QWAVE_TYPE_SINE, sample_rate, frequency, bias, seed);
qwave_amp_set(&gen, amplitude);
float sample = qwave_output(&gen);
```

波形发生器适合做传感器、控制器和滤波器测试激励。具体枚举名称和参数范围
以 `qwave.h` 为准。

## 5. 注意事项

1. `edegree`、位置和速度接口使用角度制；电流使用安培，电压使用伏特，功率使用瓦特。
2. `pwm_max` 是 PWM 比较值上限，库输出的是比较值，不是占空比百分数。
3. 电流采样的零点、相序、编码器方向和电角度偏置必须在应用层校准。
4. 首次调试应先使用低电压、限流和开环/轴对齐流程，再逐步启用电流环和外环。
5. API 返回 `-1` 或状态进入错误时，不应继续向功率级写入正常 PWM。
6. 本库没有替代硬件级安全链路；急停、过流、短路、欠压和驱动故障应由硬件或底层驱动独立处理。

## 6. 文件许可

许可证信息见 [LICENSE](LICENSE)。

