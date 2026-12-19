# 05 MPC 计算耗时基线与浮点选项

日期：2026-12-14（分支 `feat/mpc-timing`）。本文记录**怎么测**、**测什么**、
以及围绕"用 hpm_math 加速"的结论。实测数字要等板子重新上电后跑 `mpc` 命令填进来，
下面先给可复现的方法和静态估算。

---

## 1. 被测的是什么

与 `docs/mpc_hpm6754/HPM6754_MPC5_方案.md` 同规模：

| 项 | 值 |
| --- | --- |
| 状态 x | 10 维（s, ds, yaw, dyaw, θL, dθL, θR, dθR, pitch, dpitch） |
| 输入 u | 4 维（TwL, TwR, TbL, TbR） |
| 预测步数 N | 5 → 50 行预测、**20 个决策变量** |
| 求解器 | 投影梯度（箱约束），每次迭代 = H·U（20×20）+ 逐元素投影 |
| 计时 | `mchtmr` 24 MHz 计数：1 tick = 1/24 µs = 34 CPU 周期 |

单次"控制步"包含：① 组装 g（Φx0 − Xref → ΓᵀQbar·X）；② K 次投影梯度迭代；
③ warm start 左移。预处理（Φ/Γ/H）只在启动时做一次，单独计时。

## 2. 怎么跑

```powershell
# 软浮点（默认，rv32imac / ilp32）
build.cmd
# 串口里：
mpc            # 默认 50 次迭代、100 样本
mpc 20 200     # 20 次迭代、200 样本
mpc 100 50     # 100 次迭代

# 硬浮点（rv32imafc / ilp32f，独立 build_fpu 目录）
build.cmd -Fpu
```

上电时也会打印一次预处理耗时，例如：

```
[mpc] 预处理 Φ/Γ/H 一次: ... us (... kcycle)
[mpc] 规模: x=10, u=4, N=5 -> 预测 50 行 / 20 个决策变量
```

## 3. 关于 hpm_math：能用哪部分、不能用的原因

先楫的 `hpm_math` 中间件由两部分组成：

| 部分 | 内容 | 本工程能否用 |
| --- | --- | --- |
| `hpm_math.h`（746 KB，526 个 `static inline`） | 函数**声明 + 分发包装**，实际实现指向 `riscv_dsp_*` | ⛔ 包装层可用，但实现要链库 |
| `nds_dsp/gcc/libdsp*.a` | 预编译 Andes DSP 库（`-mext-dsp` 编译） | ⛔ 见下 |

实测三条都堵死：

1. **编译器不支持 DSP 扩展**：`riscv32-unknown-elf-gcc` 不认 `-mext-dsp`，
   `-march=..._mext` 也报 unknown ISA；本机只有标准 HPM 工具链，没有 `nds-gcc`。
2. **硬浮点库 ABI 不匹配**：`libdspf.a`（单精度硬浮点）、`libdspd.a`（双精度）
   与工程默认的 `-mabi=ilp32` 冲突 —— 链接报
   `can't link single-float modules with soft-float modules`。
3. **软浮点库用了私有重定位**：`libdsp.a` 虽然能链上（软浮点），但含 Andes 私有
   重定位 `0xf1/0xf5`，本 binutils 报 `unsupported relocation type`，产物不可信。

结论：**要用 hpm_math 的 DSP 矩阵加速，必须换 Andes 的 `nds-gcc` 工具链**
（先楫 SDK 里 `hpm_math/CMakeLists.txt` 也是这么写死的：
`hpm_math middleware must use nds toolchain`）。本工程保持标准工具链，
`mpc_bench.c` 里保留了 `APP_MPC_USE_HPM_MATH_DSP` 开关和同签名调用点，
将来换工具链时置 1 即可切到 `hpm_dsp_mat_mult_f32()`。

## 4. 更划算的一步：打开硬件浮点（已实现）

HPM6750 的 D25F 核带单精度 FPU，但 SDK 默认用 `rv32imac/ilp32`（**软浮点**），
所有 float 运算走 libgcc 的 `__mulsf3/__addsf3`。MPC 是纯浮点负载，这一项比
"找 DSP 库"影响更大，而且不需要换工具链：

```
.\build.ps1 -Fpu          # -march=rv32imafc_zicsr_zifencei -mabi=ilp32f
```

实测代码生成差异（同一份 `mpc_bench.c`）：

| 构建 | 浮点指令 | `Mpc_One_Step` 大小 | FLASH |
| --- | --- | --- | --- |
| 软浮点（默认） | 调用 `__mulsf3/__addsf3` | 1124 B | 132,856 B |
| 硬浮点（-Fpu） | `fmul.s / fadd.s` | 1022 B | 130,696 B |

> 注意 ABI 变了：两种构建用不同目录（`build/` 与 `build_fpu/`），不能混用目标文件。

## 5. 实测结果（2026-12-14，板上）

条件：N=5 / 20 个决策变量 / 50 次投影梯度迭代 / 100 个样本；`mchtmr` 24 MHz 计时。
MCU 816 MHz，测试期间遥控、电机、惯导均未接（控制环处于 DISABLED）。

| 构建 | 优化 | MPC avg | min | max | 预处理 Φ/Γ/H | 控制链 max |
| --- | --- | --- | --- | --- | --- | --- |
| 软浮点 rv32imac | -O0 Debug | **3543 µs** | — | 3578 µs | — | 372 µs |
| 软浮点 rv32imac | **-O3 Release** | **2953 µs** | 2942 µs | 2974 µs | 7439 µs | 292 µs |
| 硬浮点 rv32imafc | -O0 Debug | 1147 µs | 1147 µs | 1157 µs | 4131 µs | 236 µs |
| 硬浮点 rv32imafc | **-O3 Release** | **224 µs** | 224 µs | 230 µs | 805 µs | 待补 |

原始读数（`g_Mpc_Result`，可用调试器直接读，不依赖串口）：

```
硬浮点 Release : Iterations=50 Runs=100 Avg_Us=224 Min_Us=224 Max_Us=230 Avg_Cycles=182954 Preprocess_Us=805
软浮点 Release : Iterations=50 Runs=100 Avg_Us=2953 Min_Us=2942 Max_Us=2974 Avg_Cycles=2409782 Preprocess_Us=7439
```

判读：

1. **软浮点无论怎么优化都不行**：-O3 只从 3.54 ms 降到 2.95 ms（瓶颈是 libgcc 的
   `__mulsf3/__addsf3`，不是循环开销）。
2. **硬浮点 -O3 = 224 µs/步（≈18.3 万周期），单次迭代 ≈4.5 µs**，与静态估算吻合。
3. 加上实测控制链 max 292 µs，**总链路 ≈ 516 µs = 1 kHz 周期的 52%**，余量约 48%。
4. 预处理（Φ/Γ/H）在硬浮点下 805 µs、软浮点 7.4 ms，只在上电做一次，可忽略。

> 关于 1 kHz 的结论：**硬浮点 + Release 可以达到 1 kHz**；软浮点不行；
> 2 kHz 需要把控制链再压到 ~250 µs 以内（或 MPC 降迭代/搬 core1）。

## 5.1 静态估算（与实测对照）

按内层循环 20×20 = 400 次乘加、单精度估算：

| 构建 | 单次迭代 | 50 次迭代 + g 组装 | 1 kHz 预算占用 |
| --- | --- | --- | --- |
| 软浮点 | ≈ 40–45 µs（约 3.5 万周期） | ≈ 2.0–2.3 ms | ❌ 超时 2 倍 |
| 硬浮点 | ≈ 3 µs（约 2.5 千周期） | ≈ 0.15–0.2 ms | ✅ 约 15–20% |

这只是量级估算，真实值以板上 `mpc` 输出为准（含缓存、总线、浮点依赖停顿）。
如果实测硬浮点确实在 0.2 ms 级，则 1 kHz 上 MPC 有余量，可以按
`docs/mpc_hpm6754` 的 Phase 6 推进；若余量不足，优先降迭代次数或把求解放 core1。

## 6. 下一步

1. 板子重新上电后跑 `mpc 20/50/100`，把软/硬浮点两组数字填进第 5 节。
2. 若决定走"真 DSP"，需要装 Andes `nds-gcc` 工具链，然后把
   `APP_MPC_USE_HPM_MATH_DSP=1` 打开做 A/B 对比。
3. 用 MuJoCo 里同一组 x0/Uref 做"CPU 侧数值一致性"复核，避免只测速度不验正确性。
