# =============================================================================
# RoboMaster 轮腿步兵 —— HPM6750 主控固件
#
#   MCU   : HPM6750IVM1（双 RISC-V，816MHz）
#   Board : 野火 HPM6750 开发板（BTB 核心板 + 底板，自定义 board 端口）
#   RTOS  : FreeRTOS（SDK middleware，core0 单核；core1 预留）
#
# 全部路径均相对于本文件，工程可整体拷到任意目录/任意盘符：
#   - SDK      : ./hpm_sdk_localized_for_hpm6750      （本地化副本，12MB）
#   - 工具链    : ./tools/toolchain/...-win           （GCC 13.2，421MB）
#   - python   : ./tools/python3                      （配置期 SDK 需要）
#   - cmake    : ./tools/cmake                        （build.ps1 优先使用）
#   - ninja    : ./tools/ninja
# 不再依赖 HPM_SDK_BASE / GNURISCV_TOOLCHAIN_PATH 环境变量，也不需要 D:\sdk_env。
# =============================================================================
cmake_minimum_required(VERSION 3.13)

# ---------------------------------------------------------------------------
# 0. 工具链与 SDK —— 必须先于 find_package(hpm-sdk) 设置
#    SDK 的 cmake/toolchain.cmake 读的是 **环境变量** GNURISCV_TOOLCHAIN_PATH，
#    所以这里改环境变量，而不是普通 CMake 变量。
# ---------------------------------------------------------------------------
set(HPM_PROJECT_ROOT   "${CMAKE_CURRENT_SOURCE_DIR}")
set(HPM_SDK_DIR        "${HPM_PROJECT_ROOT}/hpm_sdk_localized_for_hpm6750")
set(HPM_TOOLCHAIN_DIR  "${HPM_PROJECT_ROOT}/tools/toolchain/rv32imac_zicsr_zifencei_multilib_b_ext-win")

if(NOT EXISTS "${HPM_SDK_DIR}")
    message(FATAL_ERROR "找不到本地化 SDK: ${HPM_SDK_DIR}")
endif()
if(NOT EXISTS "${HPM_TOOLCHAIN_DIR}/bin")
    message(FATAL_ERROR "找不到本地工具链: ${HPM_TOOLCHAIN_DIR}")
endif()

set(ENV{HPM_SDK_BASE}             "${HPM_SDK_DIR}")
set(ENV{GNURISCV_TOOLCHAIN_PATH}  "${HPM_TOOLCHAIN_DIR}")

# SDK 在配置期要用 python3 读 gcc 版本；ninja/cmake 也优先用工程自带的
list(APPEND CMAKE_PROGRAM_PATH
     "${HPM_PROJECT_ROOT}/tools/python3"
     "${HPM_PROJECT_ROOT}/tools/ninja"
     "${HPM_PROJECT_ROOT}/tools/cmake/bin")

# ---------------------------------------------------------------------------
# 1. 组件开关（必须在 find_package 之前）
# ---------------------------------------------------------------------------
option(MPC_HIL "UART only MuJoCo controller" OFF)
if(NOT MPC_HIL)
    set(CONFIG_FREERTOS 1)
endif()

# ---------------------------------------------------------------------------
# 2. 构建类型
#    flash_xip : 链接到外部 QSPI NOR(0x80000000)，下载后复位由 ROM 跳转执行（默认）
#    ram       : 链接到片内 ILM/DLM，调试器直接跑，掉电丢失
# ---------------------------------------------------------------------------
if(NOT DEFINED HPM_BUILD_TYPE)
    set(HPM_BUILD_TYPE "flash_xip")
endif()

set(APP_NAME rm_hpm6750_mainctrl)

# ---------------------------------------------------------------------------
# 3. 板级：自定义 board 端口通过 BOARD_SEARCH_PATH 注入，不改 SDK 的 boards/
# ---------------------------------------------------------------------------
set(BOARD            wildfire_hpm6750 CACHE STRING "target board")
set(BOARD_SEARCH_PATH "${HPM_PROJECT_ROOT}/boards" CACHE STRING "custom board path")

# ---------------------------------------------------------------------------
# 编译期包装：让 gcc 的临时文件落在 build/tmp 而不是系统 %TEMP%
#
# 某些 Windows 环境（沙箱终端、受限的 %TEMP%）下 gcc 会报
#   "Cannot create temporary file in C:\Users\...\Temp: Permission denied"
# 导致编译失败，而且只在"直接 cmake --build / IDE 构建"时出现（build.ps1 自己
# 设了 TMP 所以看不出来）。用 compiler launcher 统一处理，任何入口都生效。
#
# 注意：必须在 find_package(hpm-sdk) 之前设置——SDK 在这个调用里就创建了所有
# 库 target，launcher 是创建 target 时读取的。
# ---------------------------------------------------------------------------
if(CMAKE_HOST_WIN32 AND EXISTS "${HPM_PROJECT_ROOT}/tools/gcc-launcher.cmd")
    set(CMAKE_C_COMPILER_LAUNCHER   "${HPM_PROJECT_ROOT}/tools/gcc-launcher.cmd")
    set(CMAKE_CXX_COMPILER_LAUNCHER "${HPM_PROJECT_ROOT}/tools/gcc-launcher.cmd")
    set(CMAKE_ASM_COMPILER_LAUNCHER "${HPM_PROJECT_ROOT}/tools/gcc-launcher.cmd")
    message(STATUS "compiler launcher: tools/gcc-launcher.cmd (临时文件 -> build/tmp)")
endif()

find_package(hpm-sdk REQUIRED HINTS $ENV{HPM_SDK_BASE})

project(${APP_NAME} C CXX ASM)
# 链接也要套 launcher：gcc 链接时会给 ld 写临时响应文件，同样会撞 %TEMP% 权限。
# CMAKE_<LANG>_LINKER_LAUNCHER 从 CMake 3.27 才有；老版本（工程自带 3.24）只在
# build.ps1/build.cmd 里跑，那里已经设好 TMP，所以不影响。
if(CMAKE_HOST_WIN32 AND EXISTS "${HPM_PROJECT_ROOT}/tools/gcc-launcher.cmd")
    if(CMAKE_VERSION VERSION_GREATER_EQUAL 3.27)
        set(CMAKE_C_LINKER_LAUNCHER   "${HPM_PROJECT_ROOT}/tools/gcc-launcher.cmd")
        set(CMAKE_CXX_LINKER_LAUNCHER "${HPM_PROJECT_ROOT}/tools/gcc-launcher.cmd")
    endif()
    # 链接命令模板直接前缀 launcher（SDK 用自定义 link 规则，RULE_LAUNCH_LINK /
    # LINKER_LAUNCHER 都覆盖不到它）。gcc 链接长命令会给 ld 写 @response 临时文件，
    # 这一步同样会撞 %TEMP%。
    foreach(__lang C CXX)
        if(DEFINED CMAKE_${__lang}_LINK_EXECUTABLE)
            string(FIND "${CMAKE_${__lang}_LINK_EXECUTABLE}" "gcc-launcher" __pos)
            if(__pos EQUAL -1)
                string(REPLACE "<CMAKE_${__lang}_COMPILER>"
                       "${HPM_PROJECT_ROOT}/tools/gcc-launcher.cmd <CMAKE_${__lang}_COMPILER>"
                       CMAKE_${__lang}_LINK_EXECUTABLE "${CMAKE_${__lang}_LINK_EXECUTABLE}")
            endif()
        endif()
    endforeach()
endif()

# ---------------------------------------------------------------------------
# 4. 中断模型
#    USE_NONVECTOR_MODE=1           : FreeRTOS 的 RISC-V 移植层接管 trap，
#                                     外设中断统一经 __vector_table 分发
#    USE_SYSCALL_INTERRUPT_PRIORITY : 临界区屏蔽 PLIC 阈值而非全局 MIE，
#                                     CAN/UART 这类高优先级外设不被 RTOS 挡太久
# ---------------------------------------------------------------------------
# 让 gcc 的中间文件走管道而不是 %TEMP%：受限环境（沙箱终端）下 %TEMP% 不可写时
# 这条能同时救 C / C++ / 汇编（launcher 对 ASM 规则不生效，-pipe 对全部生效）。
sdk_compile_options(-pipe)

# ---------------------------------------------------------------------------
# 硬件浮点开关（默认关，保持与先前构建一致）
#   -DHPM_FPU=ON  -> -march=rv32imafc_zicsr_zifencei -mabi=ilp32f
#
# HPM6750 的 D25F 核带单精度 FPU。默认构建是 rv32imac/ilp32（**软浮点**），
# 所有 float 运算走 libgcc 的 __mulsf3/__addsf3，对 MPC 这种浮点密集负载会慢
# 一个数量级。工具链自带 rv32imafc/ilp32f multilib，打开这个开关即可切换。
#
# 注意：ABI 变了，必须全量重编（-Rebuild）；和预编译库混用时也要确认 ABI 一致。
# ---------------------------------------------------------------------------
option(HPM_FPU "Use hardware single-precision FPU (rv32imafc / ilp32f)" OFF)
if(HPM_FPU)
    sdk_compile_options(-march=rv32imafc_zicsr_zifencei)
    sdk_compile_options(-mabi=ilp32f)
    # 链接也必须换 ABI，否则 gcc 仍按默认 -mabi=ilp32 去挑 libm_nano.a（软浮点）
    sdk_ld_options(-march=rv32imafc_zicsr_zifencei)
    sdk_ld_options(-mabi=ilp32f)
    message(STATUS "FPU: ON  (-march=rv32imafc_zicsr_zifencei -mabi=ilp32f)")
else()
    message(STATUS "FPU: OFF (rv32imac / ilp32, 软浮点)")
endif()
sdk_compile_definitions(-DUSE_NONVECTOR_MODE=1)
sdk_compile_definitions(-DUSE_SYSCALL_INTERRUPT_PRIORITY=1)

# 工程级开关：0 = 只收发不发（台架自检），1 = 允许驱动电机
sdk_compile_definitions(-DAPP_MOTOR_OUTPUT_ENABLE=1)

# 台架：上电自动跑一次 MPC 基准（结果存 g_Mpc_Result，可在无串口时用调试器读）
option(APP_MPC_BENCH_AUTORUN "Run MPC benchmark once at boot" OFF)
if(APP_MPC_BENCH_AUTORUN)
    sdk_compile_definitions(-DAPP_MPC_BENCH_AUTORUN=1)
else()
    sdk_compile_definitions(-DAPP_MPC_BENCH_AUTORUN=0)
endif()

# ---------------------------------------------------------------------------
# 5. 头文件路径
# ---------------------------------------------------------------------------
sdk_inc(app)
sdk_inc(app/ins)
sdk_inc(app/motor)
sdk_inc(app/comm)
sdk_inc(app/ctrl)
sdk_inc(app/shell)
sdk_inc(bsp)
# 板间通信协议与 STM32 两个工程共用同一份头文件（仓库根目录 Common/）
sdk_inc("${HPM_PROJECT_ROOT}/../Common")

# ---------------------------------------------------------------------------
# 6. 源文件
# ---------------------------------------------------------------------------
# 入口 / RTOS / 状态 / 日志 / 命令行

if(MPC_HIL)
    set(MPC_DIR "${HPM_PROJECT_ROOT}/../MuJoCo_WheeledLeg/embedded_mpc")
    sdk_inc("${MPC_DIR}")
    sdk_app_src(app/hil_main.c)
    sdk_app_src("${MPC_DIR}/explicit_mpc.c")
else()
sdk_app_src(app/app_main.c)
sdk_app_src(app/app_rtos.c)
sdk_app_src(app/app_state.c)
sdk_app_src(app/app_log.c)
sdk_app_src(app/shell/app_shell.c)

# 惯性导航
sdk_app_src(app/ins/app_ins.c)
sdk_app_src(app/ins/hi14.c)

# 电机与总线
sdk_app_src(app/motor/dm_motor.c)
sdk_app_src(app/motor/motor_bus.c)

# 通信
sdk_app_src(app/comm/app_boardlink.c)
sdk_app_src(app/comm/app_remote.c)

# 控制
sdk_app_src(app/ctrl/pid.c)
sdk_app_src(app/ctrl/vmc.c)
sdk_app_src(app/ctrl/leg_ctrl.c)
sdk_app_src(app/ctrl/balance.c)
sdk_app_src(app/ctrl/control.c)
sdk_app_src(app/ctrl/mpc_bench.c)

# BSP（面向对象驱动）：CAN FD / UART(RS485+DMA) / DMA / SPI / I2C
set(BSP_SOURCES
    bsp/bsp_dma.c
    bsp/bsp_can.c
    bsp/bsp_uart.c
    bsp/bsp_spi.c
    bsp/bsp_i2c.c
)
foreach(src ${BSP_SOURCES})
    sdk_app_src(${src})
endforeach()

endif() # MPC_HIL
# 数学库：VMC 的 sinf/cosf/atan2f/sqrtf 来自 newlib libm（SDK 默认只链 libc/libgcc）
# 不能用 CMSIS-DSP：那是 ARM 的预编译库，RISC-V 上不可用。
target_link_libraries(app PRIVATE m)

# ---------------------------------------------------------------------------
# 7. IDE 工程（SES / IAR），不影响命令行构建
# ---------------------------------------------------------------------------
generate_ide_projects()