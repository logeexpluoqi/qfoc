# TinyControl

TinyControl 包含七个离散控制、观测、滤波与信号生成算法库：`TinyPid`（梯形积分增量式 PID）、`TinyDob`（一阶低通模型逆扰动观测器）、`TinyEso`（归一化扩张状态观测器）、`TinyLpf`（滑动平均与一阶/二阶巴特沃斯低通）、`TinyNotch`（二阶双线性陷波）、`Hpf`（一阶/二阶巴特沃斯高通）、`QWave`（波形发生器）。所有库都只做单步递推，不碰外设、不分配内存、无全局状态；除 `TinyNotch` 只在初始化/改参时调用 `math.h` 的 `expf/cosf/sqrtf` 外，其余库不依赖 libm。

**边界**

| 库内 | 库外 |
|---|---|
| 离散递推、历史状态保存 | 采样、单位换算、控制周期定时 |
| 参数合法性校验、输出/状态限幅 | 增益与滤波器带宽整定 |
| 内部状态的归一化与复位 | 将估计值接入控制环做前馈或补偿 |

**约定**

| 项 | 约定 |
|---|---|
| 浮点类型 | `fp_t`，默认 `float`，单精度运算 |
| 实例 | 全部由调用者定义，无全局状态、无动态分配 |
| 空指针 | 返回数值的 `calc`/`output` 返回 0，返回状态码的接口返回 -1 |
| 线程安全 | 不保证；同一实例只能在一个中断或任务中调用 |
| 调用周期 | 观测器按构造时的采样周期运行，滤波器按 `fs` 运行，二者都必须与实际调用频率一致 |

---

## 目录

- [1. TinyPid](#1-tinypid)
- [2. TinyDob](#2-tinydob)
- [3. TinyEso](#3-tinyeso)
- [4. TinyLpf](#4-tinylpf)
- [5. TinyNotch](#5-tinynotch)
- [6. Hpf](#6-hpf)
- [7. QWave](#7-qwave)
- [8. 选型](#8-选型)

---

## 1. TinyPid

### 1.1 原理

采用增量式（速度式）PID，每次只计算输出增量并累加到上一次输出：

$$
\Delta u[k] = k_p\left(e[k]-e[k-1]\right) + \frac{k_i}{2}\left(e[k]+e[k-1]\right) + \left(d_f[k]-d_f[k-1]\right)
$$

$$
u[k] = u[k-1] + \Delta u[k]
$$

其中 $e[k] = r[k] - y[k]$，微分项先对误差后向差分得到的原始微分量做一阶低通再取增量：

$$
d_{raw}[k] = k_d\left(e[k]-e[k-1]\right)
$$

$$
d_f[k] = \alpha\,d_{raw}[k] + (1-\alpha)\,d_f[k-1]
$$

等价实现为 `d_f = d_k1 + alpha * (raw_d - d_k1)`。$\alpha \in (0,1]$：$\alpha=1$ 时 $d_f[k]=d_{raw}[k]$，退化为原始微分项 $k_d(e[k]-2e[k-1]+e[k-2])$；$\alpha$ 越小，微分项低通截止越低、对测量噪声抑制越强，但相位滞后越大。若用连续截止频率 $f_d$ 整定，近似关系为 $\alpha \approx 1-e^{-2\pi f_d T_s}$。

三项分别对应：

- 比例项：$k_p(e[k]-e[k-1])$，只对误差变化量作用；
- 积分项：$\dfrac{k_i}{2}(e[k]+e[k-1])$，采用梯形（Tustin）积分，等价于 $\int e\,dt$ 的梯形离散，精度比后向矩形高、相位滞后更小；
- 微分项：先对 $d_{raw}$ 做一阶低通再取差分。微分本身保持后向差分，避免纯微分 Tustin 离散在 $z=-1$ 处引入极点。

积分作用隐含在 $u[k]=u[k-1]+\Delta u[k]$ 的累加中，内部状态 `y_k1` 就是累加器。输出限幅在每个周期末尾执行，且限幅后的值写回 `y_k1`，因此积分累加器本身被限制在 $[-olim, olim]$ 内，不会发生积分饱和，无需额外抗饱和逻辑。

注意公式中没有采样周期参数，`ki`、`kd` 必须是已经折入采样周期的离散增益：由连续参数 $K_i$、$K_d$ 换算时为 $k_i = K_i T_s$、$k_d = K_d / T_s$。初始化或 `pid_reset()` 后 `e_k1 = 0`、`d_k1 = 0`，第一步的积分增量为 $\frac{1}{2}k_i e[k]$。

### 1.2 API

| 字段 | 说明 |
|---|---|
| `kp`、`ki`、`kd` | 离散 PID 增益，均不小于 0 |
| `alpha` | 微分项低通系数，范围 $(0,1]$，1 表示不滤波 |
| `y_k1` | 上一周期输出，也是积分累加状态 |
| `e_k1` | 上一拍误差 |
| `d_k1` | 上一拍滤波后的微分项 |
| `olim` | 输出限幅，0 表示不限幅 |

| 函数 | 说明 | 返回 |
|---|---|---|
| `pid_init(pid, kp, ki, kd, alpha, olim)` | 写入增益、限幅与微分滤波系数并清空状态 | 指针为空、增益或限幅为负、`alpha` 不在 $(0,1]$ 返回 -1 |
| `pid_gain_set(pid, kp, ki, kd)` | 只更新增益，保留内部状态 | 非法返回 -1 |
| `pid_alpha_set(pid, alpha)` | 更新微分低通系数，保留内部状态 | 非法返回 -1 |
| `pid_calc(pid, err)` | 执行一步 PID，返回限幅后的绝对输出 | 指针为空返回 0 |
| `pid_reset(pid)` | 清空 `y_k1`、`e_k1`、`d_k1`，保留参数 | 指针为空返回 -1 |

### 1.3 示例

```c
static TinyPid owner_pid;

void owner_init(void)
{
    pid_init(&owner_pid, 2.0f, 0.05f, 0.0f, 1.0f, 12.0f);
}

float owner_step(float ref, float fb)
{
    return pid_calc(&owner_pid, ref - fb);
}
```

### 1.4 注意

- `pid_calc()` 返回的是绝对输出，不是增量。
- 微分项对误差求导，设定值阶跃时仍会出现微分冲击，增大低通时间常数（减小 `alpha`）只能削峰不能消除。
- `alpha` 过小会使微分作用相位滞后接近比例/积分通道，削弱阻尼效果，通常在 $0.05\sim0.5$ 之间按噪声水平调整。
- 增量式输出在饱和时靠丢增量实现抗饱和，解除饱和时不会出现积分残留造成的滞后。
- `pid_gain_set()` 不改变状态，在线调参时输出平滑；若希望从零重新开始，调参后显式调用 `pid_reset()`。
- `pid_reset()` 会立即把输出基准清零，若闭环正在运行，应在停机或切换控制模式时调用。

---

## 2. TinyDob

### 2.1 原理

被控对象模型

$$
J\frac{dv}{dt} = K_t i + d
$$

其中 $v$ 为速度，$i$ 为电流，$K_t$ 为转矩常数，$d$ 为负载转矩、摩擦、模型失配等总扰动。用标称转动惯量 $J_n$ 构造逆模型并经过一阶低通 $Q(s)$ 得到扰动估计：

$$
\hat d(s) = Q(s)\left(J_n s\,v(s) - K_t i(s)\right),\qquad Q(s)=\frac{1}{\tau s+1}
$$

滤波器时间常数 $\tau = 1/(2\pi f_o)$，$f_o$ 为低通截止频率。对 $s$ 作后向欧拉离散 $s \to (1-z^{-1})/T_s$，整理得递推式：

$$
\hat d[k] = \frac{\tau}{\tau+T_s}\hat d[k-1] + \frac{J_n}{\tau+T_s}\left(v[k]-v[k-1]\right) - \frac{K_t T_s}{\tau+T_s}i[k]
$$

实现中记 $b_0 = 1/(\tau+T_s)$，即

```
d_hat = b0*tau*d_hat_k1 + b0*Jn*(v - v_k1) - b0*Kt*Ts*i
```

**稳定性**

离散极点为 $\dfrac{\tau}{\tau+T_s}$，对任意 $f_o>0$、$T_s>0$ 都严格落在单位圆内，因此后向欧拉离散的 DOB 无条件稳定，$f_o$ 没有上限，只用来权衡扰动抑制速度与速度测量噪声放大。系数由 $\tau$、$T_s$ 直接给出，不做额外归一化，常规参数下 `float` 足够。

**模型失配**

$J_n = J$ 时 $\hat d$ 收敛到真实外部负载转矩；$J_n \ne J$ 时惯量误差 $(J-J_n)\dot v$ 会被折算进 $\hat d$。增大 $J_n$ 会使估计更快但噪声更大。

**瞬态抑制**

加速、减速阶段名义逆模型会把指令加速度误判为扰动。`tinydob_update_transient_suppression()` 根据速度误差比

$$
r = \frac{|v_{ref} - v|}{|v_{ref}| + 10^{-6}}
$$

对输出做门控：$r \le 0.5$ 返回 $\hat d$；$0.5 < r \le 1$ 返回 $(1-r)\hat d$；$r > 1$ 返回 0。内部状态 `v_k1`、`d_hat_k1` 不受门控影响，仍按 `tinydob_update()` 更新。

### 2.2 API

| 字段 | 说明 |
|---|---|
| `Jn`、`Kt` | 标称惯量与转矩常数 |
| `Ts` | 采样周期 (s) |
| `tau`、`b0` | 一阶低通时间常数与离散增益 |
| `v_k1`、`d_hat_k1` | 上一拍速度与扰动估计 |

| 函数 | 说明 | 返回 |
|---|---|---|
| `tinydob_init(dob, fo, Jn, Kt, Ts)` | 设置参数并清零状态 | 指针为空或任一参数非正返回 -1，实例不变 |
| `tinydob_update(dob, i, v)` | 执行一步观测，返回扰动转矩估计 | 指针为空返回 0 |
| `tinydob_update_transient_suppression(dob, i, v, vref)` | 执行一步观测并对输出门控 | 指针为空返回 0 |
| `tinydob_fo_set(dob, fo)` | 修改截止频率并重算 `tau`、`b0`，保留状态 | 指针为空或 `fo <= 0` 返回 -1 |
| `tinydob_reset(dob)` | 清零 `v_k1`、`d_hat_k1`，保留参数 | 指针为空返回 -1 |

### 2.3 示例

```c
static TinyDob owner_dob;

void owner_init(void)
{
    const float ts = 1.0f / 10000.0f;
    tinydob_init(&owner_dob, 30.0f, 2.0e-5f, 0.08f, ts);
}

float owner_disturbance(float current, float velocity, float velocity_ref)
{
    return tinydob_update_transient_suppression(&owner_dob, current, velocity, velocity_ref);
}
```

### 2.4 注意

- `tinydob_init()` 的参数顺序是 `fo, Jn, Kt, Ts`，`fo` 在最前。
- $\hat d$ 与 $K_t i$ 同单位，是转矩估计；用作前馈时电流补偿为 $i_{ff} = \hat d / K_t$。
- 输入 `i` 应使用实际施加到电机上的电流，电流采样噪声会按 $K_t T_s b_0$ 直接进入估计，速度采样噪声会按 $J_n b_0$ 进入速度差分项。
- 重新使能轴或切换模式时调用 `tinydob_reset()`，避免上一段运行的积分残留。

---

## 3. TinyEso

### 3.1 原理

被控对象模型

$$
\ddot p = b_0 i + d
$$

其中 $p$ 为位置，$i$ 为控制电流，$b_0$ 为输入增益（如 $K_t/J$），$d$ 为总扰动加速度。取状态 $x=[p,\ v,\ d]^T$，连续扩张状态观测器为

$$
\begin{aligned}
\dot{\hat p} &= \hat v + 3\omega_o(p-\hat p)\\
\dot{\hat v} &= b_0 i + \hat d + 3\omega_o^2(p-\hat p)\\
\dot{\hat d} &= \omega_o^3(p-\hat p)
\end{aligned}
$$

观测器带宽 $\omega_o = 2\pi f_o$，三个观测极点都位于 $-\omega_o$。

**为什么归一化**

若直接显式离散，增益为 $3\omega_o^2 T_s$ 与 $\omega_o^3 T_s$。以 $f_s=100\,\text{kHz}$、$f_o=7\,\text{kHz}$ 为例，这两个系数分别约为 $5.8\times10^4$ 和 $8.6\times10^8$，在 `float` 下校正增量会被大数吞掉并迅速溢出。因此对时间和幅值同时归一化：

$$
\tau = T_s\omega_o,\qquad b_u = \frac{b_0}{\omega_o^2}
$$

$$
z_1 = \hat p,\qquad z_2 = \frac{\hat v}{\omega_o},\qquad z_3 = \frac{\hat d}{\omega_o^2}
$$

所有状态和增益都落在 $O(1)$ 到 $O(p)$ 范围内。每周期先预测再校正：

$$
\begin{aligned}
z_1^- &= z_1 + \tau z_2\\
z_2^- &= z_2 + (b_u i + z_3)\tau\\
z_3^- &= z_3
\end{aligned}
$$

$$
\begin{aligned}
e &= p - z_1^-\\
z_1 &= z_1^- + 3\tau e\\
z_2 &= z_2^- + 3\tau e\\
z_3 &= z_3^- + \tau e
\end{aligned}
$$

校正后对 $z_3$ 做对称限幅 $|z_3| \le sat_{z3}$，其中 $sat_{z3} = sat_d/\omega_o^2$，$sat_d$ 是用户给出的物理加速度限值。输出还原为

$$
\hat p = z_1,\qquad \hat v = \omega_o z_2,\qquad \hat d = \omega_o^2 z_3
$$

**稳定域**

记状态估计误差 $e = x - z$，上述预测-校正结构的离散误差矩阵为

$$
A = \begin{bmatrix}
1-3\tau & \tau-3\tau^2 & 0\\
-3\tau & 1-3\tau^2 & \tau\\
-\tau & -\tau^2 & 1
\end{bmatrix}
$$

特征方程令 $s=\lambda-1$ 可写为

$$
s^3 + 3\tau(\tau+1)s^2 + \tau^2(\tau+3)s + \tau^3 = 0
$$

第一个离开单位圆的极点在 $\lambda=-1$ 处穿越，代入得到

$$
\tau^3 - 6\tau^2 - 12\tau + 8 = (\tau+2)(\tau^2-8\tau+4)=0
$$

有效根为

$$
\tau_{max} = 4 - 2\sqrt{3} \approx 0.5359
$$

该上限只由离散结构决定，与 $f_o$ 无关，但 $\tau = T_s\cdot 2\pi f_o$ 随 $f_o$ 增大。换算成带宽上限：

$$
f_o < \frac{\tau_{max}}{2\pi T_s} \approx 0.0853 f_s
$$

即 $f_s=100\,\text{kHz}$ 时理论极限约 $8.53\,\text{kHz}$。`tinyeso_init()` 与 `tinyeso_fo_set()` 在 $\tau \ge \tau_{max}$ 时返回 -1 并保持实例不变。注意这不是普通前向欧拉观测器的 $0<\tau<2$，预测-校正结构稳定域更小。

**带宽重调**

`tinyeso_fo_set()` 改变 $\omega_o$ 时，会先把 $z_2$、$z_3$、$sat_{z3}$ 按旧 $\omega_o$ 还原为物理量，再按新 $\omega_o$ 重新归一化，并同步换算 $b_u$、$sat_{z3}$ 与增益，使物理状态估计与物理饱和限在重调前后保持连续。

### 3.2 API

| 字段 | 说明 |
|---|---|
| `Ts`、`wo`、`tau` | 采样周期、观测带宽、归一化步长 |
| `l1`、`l2`、`l3` | 归一化校正增益 $3\tau$、$3\tau$、$\tau$ |
| `bu` | 归一化输入增益 $b_0/\omega_o^2$ |
| `z1`、`z2`、`z3` | 归一化观测状态 |
| `sat_z3` | 归一化扰动限幅 $sat_d/\omega_o^2$ |

| 函数 | 说明 | 返回 |
|---|---|---|
| `tinyeso_init(eso, ts, b0, fo, sat_d)` | 设置参数、计算增益并清零状态 | 指针为空、参数非正或 $\tau \ge \tau_{max}$ 返回 -1，实例不变 |
| `tinyeso_fo_set(eso, fo)` | 修改带宽，保持物理状态估计与饱和限连续 | 同上 |
| `tinyeso_update(eso, p, i, &p_hat, &v_hat, &d_hat)` | 执行一步预测与校正 | 任一指针为空返回 -1，否则 0 |
| `tinyeso_reset(eso)` | 清零 `z1`、`z2`、`z3`，保留配置 | 指针为空返回 -1 |

### 3.3 示例

```c
static TinyEso owner_eso;

void owner_init(void)
{
    const float ts = 1.0f / 10000.0f;
    tinyeso_init(&owner_eso, ts, 80.0f, 500.0f, 4000.0f);
}

void owner_observe(float pos, float current, float *pos_hat, float *vel_hat, float *dist)
{
    tinyeso_update(&owner_eso, pos, current, pos_hat, vel_hat, dist);
}
```

### 3.4 注意

- `sat_d` 与 $\hat d$ 同单位（加速度），不是归一化值；内部存储的 `sat_z3` 会随 `fo` 重新换算。
- `d_hat` 用于前馈时，控制量补偿为 $i_{comp} = -\hat d / b_0$，再叠加到控制器输出。
- $z_3$ 限幅作用在校正之后，饱和期间观测器变得非线性，带宽应留出余量，实际使用远小于理论 $0.0853 f_s$。
- 初始化与 `tinyeso_reset()` 后位置、速度、扰动估计均为 0，首次切入闭环前应先让观测器收敛或直接用当前测量值初始化。
- 位置测量噪声会被观测器按带宽放大到 $\hat v$、$\hat d$，高带宽同时意味着更大的噪声。

---

## 4. TinyLpf

`tinylpf` 提供三种低通滤波器：滑动平均、一阶巴特沃斯、二阶巴特沃斯。巴特沃斯滤波器采用双线性变换并做截止频率预畸变，因此 $-3\text{dB}$ 截止点精确落在 `fc`，且要求 `fc < fs/2`；不使用 `math.h`，内部 `lpf_tan_()` 在初始化或改参时计算 $\tan(\pi f_c/f_s)$。

### 4.1 滑动平均 LpfMaf

长度为 $N$ 的滑动平均：

$$
y[k] = \frac{1}{N}\sum_{i=0}^{N-1} x[k-i]
$$

实现上维护窗口累加和 `sum`，每步减去被覆盖的旧值并加入新值，单步计算量为一次减法、一次加法、一次除法（`sum / wsz`），不需要每次遍历窗口。启动后前 $N-1$ 个输出为部分窗口平均，可用 `lpf_maf_reset(maf, org)` 将窗口填满初值 `org`，此时 `sum = org * N`，首拍即输出 `org`。群延迟约 $(N-1)/2$ 个采样周期，幅频在 $f_s/N$ 的整数倍处有零点。

| 字段 | 说明 |
|---|---|
| `wind` | 调用者提供的窗口缓冲区 |
| `sum` | 窗口内采样值之和 |
| `wsz` | 窗口长度 $N$ |
| `index` | 下一个写入位置 |

| 函数 | 说明 | 返回 |
|---|---|---|
| `lpf_maf_init(maf, wind, wsz)` | 绑定缓冲区并清零窗口与索引 | 指针为空、缓冲区为空或 `wsz == 0` 返回 -1 |
| `lpf_maf_calc(maf, x)` | 推入一个采样并返回平均值 | 指针为空返回 0 |
| `lpf_maf_reset(maf, org)` | 窗口全部设为 `org` 并同步累加和 | 无 |

### 4.2 一阶巴特沃斯 LpfButter1

一阶巴特沃斯模拟原型就是 RC 低通：

$$
H(s) = \frac{\omega_c}{s+\omega_c}
$$

令预畸变系数

$$
K = \tan\left(\frac{\pi f_c}{f_s}\right)
$$

双线性变换后

$$
H(z) = \frac{\alpha\left(1+z^{-1}\right)}{1-\beta z^{-1}},\qquad
\alpha = \frac{K}{1+K},\quad \beta = 1-2\alpha
$$

差分方程：

$$
y[k] = \alpha\left(x[k]+x[k-1]\right) + \beta\,y[k-1]
$$

直流增益为 1，Nyquist 处有零点，$-3\text{dB}$ 点精确位于 `fc`，之后按 $-20\text{dB/dec}$ 衰减。

| 字段 | 说明 |
|---|---|
| `fs`、`fc` | 采样频率与截止频率 (Hz) |
| `alpha`、`beta` | 前向系数 $b_0=b_1=\alpha$，反馈系数 $-a_1=\beta$ |
| `x_k1`、`y_k1` | 上一拍输入与输出 |

| 函数 | 说明 | 返回 |
|---|---|---|
| `lpf_butter1_init(butter1, fs, fc)` | 计算系数并清零历史状态 | 指针为空、`fs <= 0`、`fc <= 0` 或 `fc >= fs/2` 返回 -1 |
| `lpf_butter1_fc_set(butter1, fc)` | 修改截止频率并重算系数，保留历史状态 | 非法返回 -1 |
| `lpf_butter1_reset(butter1)` | 清零 `x_k1`、`y_k1` | 无 |
| `lpf_butter1_calc(butter1, x)` | 执行一步滤波并返回输出 | 指针为空返回 0 |

### 4.3 二阶巴特沃斯 LpfButter2

二阶巴特沃斯模拟原型（$Q=1/\sqrt{2}$）：

$$
H(s) = \frac{\omega_c^2}{s^2+\sqrt{2}\omega_c s+\omega_c^2}
$$

同样取 $K=\tan(\pi f_c/f_s)$，记 $D = 1+\sqrt{2}K+K^2$，双线性变换系数为

$$
b_0=b_2=\frac{K^2}{D},\qquad b_1=\frac{2K^2}{D}
$$

$$
a_1=\frac{2K^2-2}{D},\qquad a_2=\frac{1-\sqrt{2}K+K^2}{D}
$$

差分方程：

$$
y[k]=b_0x[k]+b_1x[k-1]+b_2x[k-2]-a_1y[k-1]-a_2y[k-2]
$$

直流增益为 1，$-3\text{dB}$ 点精确位于 `fc`，之后按 $-40\text{dB/dec}$ 衰减，通带最大平坦。`fc < fs/2` 时两个极点严格位于单位圆内。

| 字段 | 说明 |
|---|---|
| `fs`、`fc` | 采样频率与截止频率 (Hz) |
| `b0`、`b1`、`b2` | 前向系数，$b_1=2b_0$，$b_2=b_0$ |
| `a1`、`a2` | 反馈系数，差分方程中取负号 |
| `x_k1`、`x_k2` | 前两拍输入 |
| `y_k1`、`y_k2` | 前两拍输出 |

| 函数 | 说明 | 返回 |
|---|---|---|
| `lpf_butter2_init(butter2, fs, fc)` | 计算系数并清零历史状态 | 指针为空、`fs <= 0`、`fc <= 0` 或 `fc >= fs/2` 返回 -1 |
| `lpf_butter2_fc_set(butter2, fc)` | 修改截止频率并重算系数，保留历史状态 | 非法返回 -1 |
| `lpf_butter2_reset(butter2)` | 清零四拍延迟线 | 无 |
| `lpf_butter2_calc(butter2, x)` | 执行一步滤波并返回输出 | 指针为空返回 0 |

### 4.4 示例

```c
static LpfButter1 owner_lpf_iq;
static LpfButter2 owner_lpf_vel;

void owner_filter_init(void)
{
    lpf_butter1_init(&owner_lpf_iq, 21000.0f, 3500.0f);
    lpf_butter2_init(&owner_lpf_vel, 1000.0f, 80.0f);
}

float owner_filter_iq(float iq)
{
    return lpf_butter1_calc(&owner_lpf_iq, iq);
}

float owner_filter_vel(float vel)
{
    return lpf_butter2_calc(&owner_lpf_vel, vel);
}
```

### 4.5 注意

- `fc_set()` 只改系数、不清历史状态，参数跳变瞬间会有短暂过渡；需要无冲击切换时先调用 `reset()`。
- 二阶滤波器前向系数随 `fc/fs` 平方减小，反馈系数 `a2` 趋近 1；`fc` 远低于 `fs` 时 `float` 有效位不足会使 `a2` 精度下降（例如 `fc/fs = 1e-4` 时 $1-a_2$ 只剩约 4 位有效数字）。
- 滑动平均的 `wind` 缓冲区由调用者提供且生命周期要覆盖滤波器，`wsz` 建议取较小值以控制群延迟。

---

## 5. TinyNotch

### 5.1 原理

二阶双线性陷波器传函：

$$
H(z)=\frac{1+c_2z^{-1}+c_3z^{-2}}{1+c_4z^{-1}+c_5z^{-2}}
$$

零极点按半径与中心频率配置：

$$
\omega_c = \frac{2\pi f_c}{f_s},\qquad
r = e^{-\pi\,\text{width}/f_s},\qquad
\rho = 1-(1-r)\sqrt{\text{depth}}
$$

$$
c_2=-2\rho\cos\omega_c,\quad c_3=\rho^2,\qquad
c_4=-2r\cos\omega_c,\quad c_5=r^2
$$

差分方程：

$$
y[k]=x[k]+c_2x[k-1]+c_3x[k-2]-c_4y[k-1]-c_5y[k-2]
$$

- 极点半径 $r<1$（`width > 0`），零点半径 $\rho\in[r,1]$，系统始终稳定；
- `depth = 0` 时 $\rho=1$，零点在单位圆上，对 `fc` 完全陷波；`depth = 1` 时 $\rho=r$，零点与极点抵消，直通；
- $0<\text{depth}<1$ 时在 `fc` 处有有限衰减，中心处幅值约等于 `depth`；
- `width` 为 `fc` 附近的 $-3\text{dB}$ 陷波带宽（窄带近似 $\text{width}\approx(1-r)f_s/\pi$）；
- `fc` 必须小于 `fs/2`，否则频率镜像。

`calc` 只有乘加，可在中断中运行；`expf/cosf/sqrtf` 只在 `init/fc_set/bw_set` 调用。`fc_set()` 与 `bw_set()` 修改参数后会重算系数并清空延迟线，避免旧状态引起瞬态；`reset()` 只清延迟线。

### 5.2 API

| 字段 | 说明 |
|---|---|
| `fs`、`fc` | 采样频率与陷波中心频率 (Hz) |
| `width` | $-3\text{dB}$ 带宽 (Hz) |
| `depth` | 陷波深度 $[0,1]$，0 为完全陷波，1 为直通 |
| `c2`、`c3` | 分子系数 |
| `c4`、`c5` | 分母系数，差分方程中取负号 |
| `x_k1`、`x_k2` | 前两拍输入 |
| `y_k1`、`y_k2` | 前两拍输出 |

| 函数 | 说明 | 返回 |
|---|---|---|
| `notch_biquad_init(notch, fs, fc, width, depth)` | 设置参数、计算系数并清空延迟线 | 指针为空、`fs <= 0`、`fc <= 0`、`fc >= fs/2`、`width <= 0` 或 `depth` 不在 $[0,1]$ 返回 -1 |
| `notch_biquad_calc(notch, x)` | 执行一步陷波滤波并返回输出 | 指针为空返回 0 |
| `notch_biquad_fc_set(notch, fc)` | 修改中心频率，重算系数并清空延迟线 | 非法返回 -1 |
| `notch_biquad_bw_set(notch, width, depth)` | 同时修改带宽与深度，重算系数并清空延迟线 | 非法返回 -1 |
| `notch_biquad_reset(notch)` | 只清空延迟线，保留系数 | 无 |

### 5.3 示例

```c
static NotchBiquad owner_notch;

void owner_notch_init(void)
{
    notch_biquad_init(&owner_notch, 21000.0f, 1000.0f, 80.0f, 0.0f);
}

float owner_notch_step(float iq)
{
    return notch_biquad_calc(&owner_notch, iq);
}
```

### 5.4 注意

- `depth` 的语义与名字相反：0 是完全陷波，1 是直通；需要部分衰减时取 $0<\text{depth}<1$。
- 陷波器对中心频率漂移敏感，`fc` 与实际干扰频率偏差超过 `width/2` 时衰减明显变差，必要时用 `fc_set()` 在线跟踪。
- 重调 `fc/width/depth` 会清零延迟线，带来一次短时瞬态，不宜在高速控制环内高频调用。
- 与低通滤波器串联时，先陷波后低通可减少低频段相移；具体顺序按噪声频谱和环路相位裕度确定。

---

## 6. Hpf

`hpf` 提供一阶巴特沃斯高通 `Hpf1` 和二阶巴特沃斯高通 `Hpf2`。与 `TinyLpf` 的低通采用同一套双线性变换和截止预畸变：$K=\tan(\pi f_c/f_s)$，$-3\text{dB}$ 点精确落在 `fc`，要求 `fc < fs/2`。实现不使用 `math.h`，内部 `hpf_tan_()` 在初始化与改参时用多项式计算 $\tan$。

### 6.1 一阶 Hpf1

模拟原型（RC 高通）：

$$
H(s)=\frac{s}{s+\omega_c}
$$

双线性变换后：

$$
H(z)=\frac{b_0+b_1z^{-1}}{1+a_1z^{-1}},\qquad
b_0=\frac{1}{1+K},\quad b_1=-b_0,\quad a_1=\frac{K-1}{1+K}
$$

差分方程：

$$
y[k]=b_0x[k]+b_1x[k-1]-a_1y[k-1]
$$

直流增益为 0，Nyquist 处增益为 1，$-3\text{dB}$ 点精确位于 `fc`，之后按 $-20\text{dB/dec}$ 衰减。

| 字段 | 说明 |
|---|---|
| `fs`、`fc` | 采样频率与截止频率 (Hz) |
| `b0`、`b1` | 前向系数，$b_1=-b_0$ |
| `a1` | 反馈系数，差分方程中取负号 |
| `x_k1`、`y_k1` | 上一拍输入与输出 |

| 函数 | 说明 | 返回 |
|---|---|---|
| `hpf1_init(hpf, fs, fc)` | 计算系数并清零历史状态 | 指针为空、`fs <= 0`、`fc <= 0` 或 `fc >= fs/2` 返回 -1 |
| `hpf1_fc_set(hpf, fc)` | 修改截止频率并重算系数，保留历史状态 | 非法返回 -1 |
| `hpf1_reset(hpf)` | 清零 `x_k1`、`y_k1` | 无 |
| `hpf1_calc(hpf, x)` | 执行一步滤波并返回输出 | 指针为空返回 0 |

### 6.2 二阶 Hpf2

模拟原型（$Q=1/\sqrt{2}$）：

$$
H(s)=\frac{s^2}{s^2+\sqrt{2}\omega_c s+\omega_c^2}
$$

同样取 $K=\tan(\pi f_c/f_s)$，记 $D=1+\sqrt{2}K+K^2$，双线性变换系数为

$$
b_0=b_2=\frac{1}{D},\qquad b_1=-\frac{2}{D}
$$

$$
a_1=\frac{2K^2-2}{D},\qquad a_2=\frac{1-\sqrt{2}K+K^2}{D}
$$

差分方程：

$$
y[k]=b_0x[k]+b_1x[k-1]+b_2x[k-2]-a_1y[k-1]-a_2y[k-2]
$$

直流增益为 0，Nyquist 处增益为 1，$-3\text{dB}$ 点精确位于 `fc`，之后按 $-40\text{dB/dec}$ 衰减，通带最大平坦。`fc < fs/2` 时两个极点严格位于单位圆内。

| 字段 | 说明 |
|---|---|
| `fs`、`fc` | 采样频率与截止频率 (Hz) |
| `b0`、`b1`、`b2` | 前向系数，$b_1=-2b_0$，$b_2=b_0$ |
| `a1`、`a2` | 反馈系数，差分方程中取负号 |
| `x_k1`、`x_k2` | 前两拍输入 |
| `y_k1`、`y_k2` | 前两拍输出 |

| 函数 | 说明 | 返回 |
|---|---|---|
| `hpf2_init(hpf, fs, fc)` | 计算系数并清零历史状态 | 指针为空、`fs <= 0`、`fc <= 0` 或 `fc >= fs/2` 返回 -1 |
| `hpf2_fc_set(hpf, fc)` | 修改截止频率并重算系数，保留历史状态 | 非法返回 -1 |
| `hpf2_reset(hpf)` | 清零四拍延迟线 | 无 |
| `hpf2_calc(hpf, x)` | 执行一步滤波并返回输出 | 指针为空返回 0 |

### 6.3 示例

```c
static Hpf1 owner_hpf_iq;
static Hpf2 owner_hpf_vel;

void owner_filter_init(void)
{
    hpf1_init(&owner_hpf_iq, 21000.0f, 500.0f);
    hpf2_init(&owner_hpf_vel, 1000.0f, 20.0f);
}

float owner_filter_iq(float iq)
{
    return hpf1_calc(&owner_hpf_iq, iq);
}

float owner_filter_vel(float vel)
{
    return hpf2_calc(&owner_hpf_vel, vel);
}
```

### 6.4 注意

- 高通会滤除直流分量，输出围绕零波动；含直流偏置的信号经高通后不能再用于重建绝对量。
- `fc_set()` 只改系数、不清历史状态，参数跳变瞬间会有短暂过渡；需要无冲击切换时先调用 `reset()`。
- 初始 `x_k1 = y_k1 = 0`，若输入首拍即带较大直流偏置，会产生一次与偏置同量级的瞬态尖峰；可在接入环路前先送入若干拍当前偏置让滤波器收敛。
- `fc` 越接近 `fs/2`，输出越接近逐拍差分，噪声放大越明显；`fc` 越低，低频相移越大，用于反馈通道时需留出环路稳定裕度。
- 一阶和二阶在 `fc` 处都精确为 `-3dB`：需要更陡的过渡带选 `Hpf2`，需要更小相移和更低计算量选 `Hpf1`。

---

## 7. QWave

`qwave` 是离散波形发生器 `QWaveCore`，按采样频率 `fs` 逐拍输出正弦、三角、锯齿、反锯齿、方波和伪随机噪声，支持幅值、偏置、频率、采样频率和波形类型在线修改。内部使用 1° 分辨率正弦查表加线性插值、自写的 `fmodf_()` 与 xorshift32 伪随机数，不依赖 libm。

### 7.1 原理

内部时间 `t` 在 $[0,T)$ 内循环，$T=1/f_{rq}$。每拍先按当前 `t` 计算输出，再推进相位：

$$
t \leftarrow t + \frac{1}{f_s},\qquad t \ge T \text{ 时 } t \leftarrow t - T
$$

归一化相位 $p = t\cdot f_{rq}\in[0,1)$。各波形原始输出 $w[k]\in[-1,1]$：

| 类型 | 原始输出 |
|---|---|
| `QWAVE_TYPE_SINE` | $\sin(2\pi p)$，查表加线性插值 |
| `QWAVE_TYPE_TRIANGLE` | $p<0.25: 4p$；$p<0.75: 2-4p$；否则 $4p-4$ |
| `QWAVE_TYPE_SAWTOOTH` | $2p-1$（上升） |
| `QWAVE_TYPE_ANTSAWTOOTH` | $1-2p$（下降） |
| `QWAVE_TYPE_SQUARE` | $t<T/2$ 时 $+1$，否则 $-1$ |
| `QWAVE_TYPE_NOISE` | xorshift32 状态线性映射到 $[-1,1]$ |

最终输出：

$$
y[k] = A\,w[k] + b
$$

`amp` 只缩放原始波形，不缩放直流偏置 `bias`。初始化时 `amp = 1`、`t = 0`，因此首拍输出的是 $t=0$ 处的值；当 $f_s/f_{rq}$ 为整数时每周期采样点数一致。

正弦波查表：表长 91 点（0°~90°，1° 步进），利用 $\sin$ 的周期与象限对称把任意角度折叠到 $[0^\circ,90^\circ]$，再用相邻两点线性插值；误差主要来自 1° 网格的线性插值，最大约 $2\times10^{-5}$。

伪随机噪声：xorshift32 状态在 `qwave_init()` 时由 `seed` 初始化（`seed = 0` 时取固定默认值 `2463534242UL`），每拍更新一次并线性映射到 $[-1,1]$。`qwave_reset()` 会把状态恢复到种子，同一 `seed` 的噪声序列可复现。

相位保持：`qwave_frq_set()` 修改频率时先按旧频率算出归一化相位 $p=(t\,f_{rq})\bmod 1$，再用新周期重建 $t=pT$，避免改频瞬间跳相。

### 7.2 API

| 字段 | 说明 |
|---|---|
| `type` | 波形类型 `QWaveType` |
| `fs`、`frq` | 采样频率与波形频率 (Hz) |
| `period`、`half_period` | 周期与半周期 (s)，由 `frq` 导出 |
| `t` | 当前相位对应的时间 (s) |
| `ts` | 采样步长 $1/f_s$ (s) |
| `bias`、`amp` | 直流偏置与幅值 |
| `output` | 最近一次输出值 |
| `seed`、`prng_state` | 噪声种子与当前 xorshift32 状态 |

| 函数 | 说明 | 返回 |
|---|---|---|
| `qwave_init(core, type, fs, frq, bias, seed)` | 设置类型、频率、偏置与噪声种子，`amp = 1`，相位清零 | 指针为空、`fs <= 0`、`frq <= 0` 或 `type` 非法返回 -1 |
| `qwave_output(core)` | 计算当前拍输出并推进相位 | 指针为空返回 0 |
| `qwave_signal_set(core, type)` | 切换波形类型，相位与输出清零 | 指针为空或类型非法返回 -1 |
| `qwave_frq_set(core, frq)` | 修改波形频率并保持归一化相位 | 指针为空或 `frq <= 0` 返回 -1 |
| `qwave_fs_set(core, fs)` | 修改采样频率，只更新 `fs` 与 `ts` | 指针为空或 `fs <= 0` 返回 -1 |
| `qwave_amp_set(core, amp)` | 修改幅值 | 指针为空或 `amp < 0` 返回 -1 |
| `qwave_bias_set(core, bias)` | 修改直流偏置 | 指针为空返回 -1 |
| `qwave_reset(core)` | 相位、输出清零并恢复噪声种子 | 指针为空返回 -1 |

### 7.3 示例

```c
static QWaveCore owner_wave;

void owner_wave_init(void)
{
    qwave_init(&owner_wave, QWAVE_TYPE_SINE, 10000.0f, 100.0f, 0.0f, 1);
}

float owner_wave_next(void)
{
    return qwave_output(&owner_wave);
}
```

### 7.4 注意

- 采样频率应至少为波形频率的 5 倍（`fs > 5 * frq`），否则每周期采样点过少，正弦查表和方波边沿都会失真；接口不强制校验该关系。
- 方波按 `t < half_period` 判断电平，占空比固定 50%，`qwave_frq_set()` 会同步更新 `half_period`。
- 噪声为 $[-A,A]$ 的均匀白噪声近似，不是高斯分布；`seed = 0` 与使用默认种子 `2463534242UL` 等价。
- `qwave_fs_set()` 不重算已累积的 `t`，只影响后续推进步长；运行中大幅改 `fs` 后若需重新对齐相位应调用 `qwave_reset()`。
- `qwave_signal_set()` 会把相位和输出清零，相当于从新波形的起点开始。

---

## 8. 选型

| 库 | 用途 | 需要反馈 | 输出 |
|---|---|---|---|
| `TinyPid` | 闭环误差控制 | 被控量误差 | 控制量（绝对输出） |
| `TinyDob` | 速度环/转矩环扰动前馈 | 电流 + 速度 | 扰动转矩估计 |
| `TinyEso` | 无速度传感器或 ADRC 扰动前馈 | 电流 + 位置 | 位置、速度、扰动加速度估计 |
| `TinyLpf` | 通用测量平滑、高频噪声抑制 | 采样值 | 平滑后的采样值 |
| `TinyNotch` | 抑制电流/速度反馈中的固定频率窄带干扰 | 采样值 | 陷波后的采样值 |
| `Hpf1`/`Hpf2` | 去除测量或给定中的直流偏置与低频漂移 | 采样值 | 高通后的动态分量 |
| `QWaveCore` | 给定信号、扫频或扰动注入波形生成 | 无（自激） | 波形采样值 |

`TinyDob` 与 `TinyEso` 本身不构成闭环，只输出估计值，是否做前馈补偿以及如何限幅由调用者决定。
