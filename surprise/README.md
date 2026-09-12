# surprise

`surprise` 是一组面向嵌入式控制、信号处理和测试的轻量级 C 组件。
模块采用面向实例的 API，由调用者管理对象生命周期和采样时序，不依赖 RTOS
或动态内存分配，适合用于电机控制、传感器信号处理和控制算法验证。

## 特性

- 纯 C 实现，适合资源受限的嵌入式环境
- 无全局运行时状态，可创建多个独立实例
- 不绑定具体 MCU、编译器或实时操作系统
- 支持静态分配，便于集成到中断和实时控制任务

## 模块

| 模块 | 文件 | 说明 |
| --- | --- | --- |
| 一阶高通滤波器 | `hpf.h`、`hpf_.c` | 去除直流分量和低频漂移 |
| 低通滤波器 | `lpf.h`、`lpf.c` | 提供滑动平均和一阶 IIR 两种实现 |
| 陷波滤波器 | `notch.h`、`notch.c` | 抑制指定中心频率附近的窄带干扰 |
| 波形发生器 | `qwave.h`、`qwave.c` | 生成正弦、三角、锯齿、方波和噪声 |
| PID 控制器 | `tinypid.h`、`tinypid.c` | 增量式离散 PID 控制 |

## 快速开始

下面的示例创建一个一阶低通滤波器，并在采样循环中逐点处理输入信号：

```c
#include "lpf.h"

static LpfIIR1 filter;

void control_init(void)
{
    lpf_iir1_init(&filter, 1000.0f, 20.0f);
}

float control_sample(float input)
{
    return lpf_iir1_calc(&filter, input);
}
```

所有模块都遵循类似的调用模式：初始化实例，在每个采样周期调用计算函数，
需要重新开始时调用复位函数。

## 集成

将需要使用的头文件加入包含路径，并把对应的实现文件加入工程。模块之间没有
统一的库初始化入口，可以按功能选择性编译。

例如，使用 GCC 编译全部模块：

```sh
gcc -std=c99 -Wall -Wextra -Isurprise \
    app.c \
    surprise/hpf_.c \
    surprise/lpf.c \
    surprise/notch.c \
    surprise/qwave.c \
    surprise/tinypid.c \
    -lm -o app
```

`notch.c` 使用数学函数，链接 GCC 时需要添加 `-lm`。实际工程中也可以只编译
需要使用的模块。

## API 使用说明

### 一阶高通滤波器

类型：`HpfIIR1`

```c
int   hpf_iir1_init(HpfIIR1 *filter, fp_t fc, fp_t fs);
fp_t  hpf_iir1_calcu(HpfIIR1 *filter, fp_t input);
int   hpf_iir1_fc_set(HpfIIR1 *filter, fp_t fc);
int   hpf_iir1_reset(HpfIIR1 *filter);
```

`fc` 和 `fs` 的单位均为 Hz。`hpf_iir1_calcu()` 应在每个采样周期调用一次，
`hpf_iir1_reset()` 会清除输入和输出历史状态。

```c
HpfIIR1 filter;
hpf_iir1_init(&filter, 5.0f, 1000.0f);
float output = hpf_iir1_calcu(&filter, input);
```

### 低通滤波器

`lpf.h` 提供滑动平均和一阶 IIR 两种实现。

#### 滑动平均滤波器

类型：`LpfMaf`

```c
int   lpf_maf_init(LpfMaf *filter, fp_t *window, size_t size);
fp_t  lpf_maf_calc(LpfMaf *filter, fp_t input);
void  lpf_maf_reset(LpfMaf *filter, fp_t value);
```

滑动平均滤波器需要调用者提供窗口缓冲区。窗口长度越大，平滑效果越明显，
但响应速度越慢。

```c
fp_t window[8];
LpfMaf filter;
lpf_maf_init(&filter, window, 8);
lpf_maf_reset(&filter, 0.0f);
float output = lpf_maf_calc(&filter, input);
```

`lpf_maf_reset()` 会使用指定值填充整个窗口，使复位后的输出从该值开始。

#### 一阶 IIR 低通滤波器

类型：`LpfIIR1`

```c
int   lpf_iir1_init(LpfIIR1 *filter, fp_t fs, fp_t fc);
int   lpf_iir1_fc_set(LpfIIR1 *filter, fp_t fc);
void  lpf_iir1_reset(LpfIIR1 *filter);
fp_t  lpf_iir1_calc(LpfIIR1 *filter, fp_t input);
```

`fs` 和 `fc` 的单位均为 Hz，且 `lpf_iir1_fc_set()` 要求 `0 < fc < fs`。

### 二阶陷波滤波器

类型：`NotchBiquad`

陷波滤波器用于抑制指定中心频率附近的机械共振或窄带噪声。

```c
int  notch_biquad_init(NotchBiquad *filter,
                       fp_t fs, fp_t fc, fp_t width, fp_t depth);
fp_t notch_biquad_calc(NotchBiquad *filter, fp_t input);
int  notch_biquad_fc_set(NotchBiquad *filter, fp_t fc);
int  notch_biquad_bw_set(NotchBiquad *filter, fp_t width, fp_t depth);
void notch_biquad_reset(NotchBiquad *filter);
```

- `fs`、`fc` 和 `width` 的单位为 Hz。
- `fc` 通常应明显低于 Nyquist 频率 `fs / 2`。
- `depth` 范围为 `[0, 1]`；`0` 表示中心频率完全陷波，`1` 表示接近直通。
- 修改中心频率、带宽或深度时会重新计算系数并清除延迟状态。

```c
NotchBiquad filter;
notch_biquad_init(&filter, 2000.0f, 100.0f, 20.0f, 0.0f);
float output = notch_biquad_calc(&filter, input);
```

### 波形发生器

类型：`QWaveGen`

每调用一次 `qwave_output()`，生成一个输出样本并推进一个采样周期。

| 枚举值 | 波形 |
| --- | --- |
| `QWAVE_TYPE_SINE` | 正弦波 |
| `QWAVE_TYPE_TRIANGLE` | 三角波 |
| `QWAVE_TYPE_SAWTOOTH` | 锯齿波 |
| `QWAVE_TYPE_ANTSAWTOOTH` | 反向锯齿波 |
| `QWAVE_TYPE_NOISE` | 伪随机噪声 |
| `QWAVE_TYPE_SQUARE` | 方波 |

```c
int  qwave_init(QWaveGen *gen, QWaveType type,
                fp_t fs, fp_t frq, fp_t bias, uint32_t seed);
fp_t qwave_output(QWaveGen *gen);
int  qwave_bias_set(QWaveGen *gen, fp_t bias);
int  qwave_fs_set(QWaveGen *gen, fp_t fs);
int  qwave_frq_set(QWaveGen *gen, fp_t frq);
int  qwave_amp_set(QWaveGen *gen, fp_t amp);
int  qwave_signal_set(QWaveGen *gen, QWaveType type);
int  qwave_reset(QWaveGen *gen);
```

```c
QWaveGen generator;
qwave_init(&generator, QWAVE_TYPE_SINE, 1000.0f, 10.0f, 0.0f, 1u);
qwave_amp_set(&generator, 2.0f);
float reference = qwave_output(&generator);
```

- `fs` 和 `frq` 的单位均为 Hz，建议 `fs > 5 * frq`。
- 输出形式为 `bias + amp * waveform`。
- 初始化后的默认振幅为 `0`，使用前应设置振幅。
- `qwave_signal_set()` 和 `qwave_reset()` 会将波形相位置零。
- `seed` 仅影响噪声波形的伪随机序列，传入 `0` 时使用默认种子。

### 增量式 PID 控制器

类型：`TinyPid`

`TinyPid` 使用增量式（速度型）离散 PID。`pid_calc()` 返回累计后的控制输出，
而不是单次输出增量。

```c
int  pid_init(TinyPid *pid, fp_t kp, fp_t ki, fp_t kd, fp_t olim);
int  pid_gain_set(TinyPid *pid, fp_t kp, fp_t ki, fp_t kd);
fp_t pid_calc(TinyPid *pid, fp_t error);
int  pid_reset(TinyPid *pid);
```

控制误差通常定义为：

```c
error = setpoint - measurement;
control = pid_calc(&pid, error);
```

- `kp`、`ki`、`kd` 和 `olim` 应为非负数。
- `olim` 是输出绝对值限制，输出范围为 `[-olim, olim]`。
- `olim == 0` 时不启用输出限幅。
- `pid_reset()` 清除输出和误差历史，但保留 PID 参数。
- `pid_gain_set()` 更新 PID 参数并重置内部状态。
- `ki`、`kd` 应结合实际控制周期进行整定。

```c
TinyPid pid;
pid_init(&pid, 0.8f, 0.05f, 0.01f, 1.0f);
float error = target - feedback;
float control = pid_calc(&pid, error);
```

## 运行约定

- 初始化函数应在第一次调用计算函数前执行。
- 计算函数应以稳定、固定的采样周期调用。
- 同一个实例不应被多个执行上下文同时修改。
- 需要多个通道时，为每个通道分别创建实例和缓冲区。
- 建议检查初始化和参数设置函数的返回值，`0` 表示成功，负值表示参数无效。
- 模块默认使用 `float`；如果工程统一定义了 `fp_t`，应确保各模块使用一致的类型。