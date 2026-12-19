# tools/ —— 工程内本地化工具与烧录脚本

这个目录让 **HPM6750 工程完全自包含**：不依赖 `D:\sdk_env`，也不需要设置
`HPM_SDK_BASE` / `GNURISCV_TOOLCHAIN_PATH` 环境变量，整个 `HPM6750/` 目录拷到
任何机器、任何盘符都能直接编译烧录（见 §3 的说明：二进制工具链不入库）。

## 1. 目录内容

| 路径 | 是否入库 | 说明 |
| --- | --- | --- |
| `toolchain/rv32imac_zicsr_zifencei_multilib_b_ext-win/` | ✗（421 MB） | RISC-V GCC 13.2.0，`riscv32-unknown-elf-*` |
| `cmake/` | ✗（95 MB） | CMake 3.24.0 |
| `ninja/` | ✗（0.5 MB） | ninja 1.11 |
| `python3/` | ✗（22 MB） | Python 3.9 embedded（SDK 配置期读 GCC 版本要用） |
| `openocd/` | 部分 | `openocd.exe` + `tcl/` 不入库；`wildfire_hpm6750.cfg` 入库 |
| `flash.ps1` | ✓ | 编译 + OpenOCD 烧写 / 擦除 / 连接自检 |
| `debug.ps1` | ✓ | 起 GDB Server（CLion / VSCode / gdb 命令行） |
| `env.ps1` | ✓ | 在当前 PowerShell 注入环境变量（dot-source 用） |
| `fetch-tools.ps1` | ✓ | 从本机 HPM SDK 安装目录还原上面这些二进制工具 |

## 2. 版本（实测通过的组合）

```
GCC      : riscv32-unknown-elf 13.2.0 (multilib, rv32imac_zicsr_zifencei)
CMake    : 3.24.0
Ninja    : 1.11
Python   : 3.9 (embeddable)
OpenOCD  : 0.12.0+dev（先楫定制，含 hpm_xpi flash 驱动）
SDK      : HPM SDK 1.12.1（已本地化进 ../hpm_sdk_localized_for_hpm6750）
```

## 3. 新机器上如何还原

```powershell
# 前提：这台机器上装过先楫 HPM SDK（例如 D:\sdk_env）
.\tools\fetch-tools.ps1                 # 默认 -Source D:\sdk_env
.\tools\fetch-tools.ps1 -Source E:\hpm_sdk_env -Force

.\build.ps1                             # 验证
```

二进制工具链放不进 Git（543 MB），所以 `tools/.gitignore` 里排除了它们 —— 这
是唯一需要“本机还原”的部分，其余（源码、SDK、脚本、配置）全部入库。

## 4. 常用命令

```powershell
.\build.ps1                       # 编译（flash_xip + Debug）
.\build.ps1 -Rebuild              # 全量重配
.\build.ps1 -Config Release       # 优化版

.\tools\flash.ps1                 # 编译 + 烧写
.\tools\flash.ps1 -Probe          # 只连接芯片自检
.\tools\flash.ps1 -Erase          # 整片擦除
.\tools\flash.ps1 -ProbeCfg jlink # 换 J-Link

.\tools\debug.ps1                 # 起 GDB Server（127.0.0.1:3333）
.\tools\debug.ps1 -Gdb            # 直接进 GDB 命令行

. .\tools\env.ps1                 # 手工用 cmake/ninja/gcc/openocd 时先跑这句
```
