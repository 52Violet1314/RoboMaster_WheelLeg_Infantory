cmake_minimum_required(VERSION 3.22)

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# Setup compiler settings
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)


# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# CMake 在配置期固定板型，并选择 Application/Device/Task 源码；硬件接线由
# BoardConfig 管理，跨板 CAN 映射由 TransportConfig 管理。所有板型统一使用 H7_Framework 产物名称。
set(H7_BOARD "SingleBoard" CACHE STRING "Firmware board role")
set_property(CACHE H7_BOARD PROPERTY STRINGS SingleBoard GimbalBoard ChassisBoard)
if(NOT H7_BOARD STREQUAL "SingleBoard" AND
   NOT H7_BOARD STREQUAL "GimbalBoard" AND
   NOT H7_BOARD STREQUAL "ChassisBoard")
    message(FATAL_ERROR "Unknown H7_BOARD: ${H7_BOARD}")
endif()
set(CMAKE_PROJECT_NAME H7_Framework)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

set(CMAKE_C_FLAGS_DEBUG "-Og -g3")
set(CMAKE_CXX_FLAGS_DEBUG "-Og -g3")

set(H7_FREERTOS_DTCM_HEAP_SIZE "49152" CACHE STRING
    "FreeRTOS heap bytes retained in DTCMRAM; the remainder is placed in RAM_D1")
if(NOT H7_FREERTOS_DTCM_HEAP_SIZE MATCHES "^[0-9]+$")
    message(FATAL_ERROR "H7_FREERTOS_DTCM_HEAP_SIZE must be an unsigned integer")
endif()
if(H7_FREERTOS_DTCM_HEAP_SIZE LESS 1024 OR
   H7_FREERTOS_DTCM_HEAP_SIZE GREATER_EQUAL 65536)
    message(FATAL_ERROR
        "H7_FREERTOS_DTCM_HEAP_SIZE must be in [1024, 65535]")
endif()
math(EXPR H7_FREERTOS_DTCM_HEAP_REMAINDER
    "${H7_FREERTOS_DTCM_HEAP_SIZE} % 8")
if(NOT H7_FREERTOS_DTCM_HEAP_REMAINDER EQUAL 0)
    message(FATAL_ERROR
        "H7_FREERTOS_DTCM_HEAP_SIZE must be 8-byte aligned")
endif()
message(STATUS
    "FreeRTOS heap: ${H7_FREERTOS_DTCM_HEAP_SIZE} bytes in DTCMRAM, remainder in RAM_D1")

# Enable CMake support for ASM and C languages
enable_language(C ASM)

include_directories(
    ${CMAKE_SOURCE_DIR}/SystemView/SEGGER
    ${CMAKE_SOURCE_DIR}/SystemView/FreeRTOS
    ${CMAKE_SOURCE_DIR}/SystemView/Config
    ${CMAKE_SOURCE_DIR}/SystemView/FreeRTOS/Config

)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME}
   
)
include("${CMAKE_SOURCE_DIR}/User_Config/Linker/h7_linker.cmake")

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

get_target_property(RTOS_SRC FreeRTOS SOURCES)

list(FILTER RTOS_SRC EXCLUDE REGEX "port\\.c$")

list(APPEND RTOS_SRC
    "${CMAKE_SOURCE_DIR}/User_Config/FreeRTOS_Patch/port_patched.c"
    "${CMAKE_SOURCE_DIR}/User_Config/FreeRTOS_Patch/heap_regions_patched.c"
)

set_target_properties(FreeRTOS PROPERTIES SOURCES "${RTOS_SRC}")
target_compile_definitions(FreeRTOS PRIVATE
    configHEAP_5_REGIONS=SYS_FreeRTOS_Heap_Regions
    H7_FREERTOS_DTCM_HEAP_SIZE=${H7_FREERTOS_DTCM_HEAP_SIZE}U
)

# CMSIS-DSP prebuilt library
set(CMSIS_DSP_LIBRARY
    "${CMAKE_CURRENT_SOURCE_DIR}/Middlewares/ST/ARM/DSP/Lib/libarm_cortexM7lfsp_math.a"
)

if(NOT EXISTS "${CMSIS_DSP_LIBRARY}")
    message(FATAL_ERROR
        "CMSIS-DSP library is missing: ${CMSIS_DSP_LIBRARY}"
    )
endif()

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/Algorithm/Basic/alg_basic.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/Algorithm/DOB/alg_dob.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/Algorithm/Filter/EKF/alg_filter_ekf.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/Algorithm/FSM/alg_fsm.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/Algorithm/Fuzzy/alg_fuzzy.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/Algorithm/Filter/Frequency/alg_filter_frequency.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/Algorithm/Filter/IIR/alg_filter_iir.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/Algorithm/Filter/Kalman/alg_filter_kalman.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/Algorithm/Filter/OneEuro/alg_filter_one_euro.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/Algorithm/Filter/Polynomial/alg_filter_polynomial.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/Algorithm/Filter/VQF/alg_filter_vqf.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/Algorithm/Matrix/alg_matrix.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/Algorithm/PID/alg_pid.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/Algorithm/Complex/alg_complex.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/Algorithm/Quaternion/alg_quaternion.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/Algorithm/Queue/alg_queue.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/Algorithm/RLS/alg_rls.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/Algorithm/Slope/alg_slope.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/Algorithm/Trajectory/alg_trajectory.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/Algorithm/SMC/alg_smc.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/BSP/ADC/bsp_adc.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/BSP/SPI/bsp_spi.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/System/callback/callback.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/System/Timestamp/sys_timestamp.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/System/IMU/sys_imu.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/System/Daemon/daemon.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/System/MessageCenter/message_center.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_Config/Board/board_tasks_common.c
        ${CMAKE_CURRENT_LIST_DIR}/User_File/System/Transport/transport_protocol.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/System/Transport/gimbal_link_protocol.c
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Device/Onboard/Power/bsp_power.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Device/Onboard/BMI088/bsp_bmi088.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Device/Onboard/BMI088/Accel/bsp_bmi088_accel.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Device/Onboard/BMI088/Accel/bsp_bmi088_accel_register.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Device/Onboard/BMI088/Gyro/bsp_bmi088_gyro.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Device/Onboard/BMI088/Gyro/bsp_bmi088_gyro_register.cpp
        ${CMAKE_CURRENT_LIST_DIR}/SystemView/SEGGER/SEGGER_RTT.c
        ${CMAKE_CURRENT_LIST_DIR}/SystemView/SEGGER/SEGGER_SYSVIEW.c
        ${CMAKE_CURRENT_LIST_DIR}/SystemView/SEGGER/SEGGER_RTT_printf.c
        ${CMAKE_CURRENT_LIST_DIR}/SystemView/FreeRTOS/SEGGER_SYSVIEW_FreeRTOS.c
        ${CMAKE_CURRENT_LIST_DIR}/SystemView/FreeRTOS/Config/SEGGER_SYSVIEW_Config_FreeRTOS.c
        ${CMAKE_CURRENT_LIST_DIR}/SystemView/SEGGER/SEGGER_RTT_ASM_ARMv7M.S
        ${CMAKE_CURRENT_LIST_DIR}/User_File/System/Init/Init.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Task/CanTxTask.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Task/StatusTask.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/System/debug/sys_debug.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/BSP/CAN/bsp_can.c
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/BSP/UART/bsp_uart.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/BSP/USB/bsp_usb.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/BSP/OSPI/bsp_ospi.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Device/Onboard/W25Q64JV/bsp_w25q64jv_register.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Device/Onboard/W25Q64JV/bsp_w25q64jv.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Device/Onboard/Buzzer/bsp_buzzer.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Device/Onboard/Key/bsp_key.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Device/Onboard/WS2812/bsp_ws2812.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Device/Peripheral/EricTool/dvc_erictool.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Device/Peripheral/Motor/DJImotor/dji_motor.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Device/Peripheral/Motor/LKmotor/lk_motor.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Device/Peripheral/Motor/VESCmotor/vesc_motor.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/Algorithm/Pulse/alg_pulse.cpp
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/Algorithm/CRC/crc8.c
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Middleware/Algorithm/CRC/crc16.c
        ${CMAKE_CURRENT_LIST_DIR}/User_File/Application/PowerControl/power_control.cpp
)

option(H7_APP_GIMBAL "Build the Gimbal application" OFF)
option(H7_APP_CHASSIS "Build the Chassis application" OFF)
option(H7_APP_SHOOT "Build the Shoot application" OFF)
option(H7_APP_CLIENT_UI "Build the referee HUD example" OFF)
option(H7_REMOTE_WFLY "Use the WFLY channel mapping for UART5 S.BUS input" OFF)
option(H7_CAN1_EXTENDED "Enable extended Classic CAN frames on CAN1" OFF)
option(H7_CAN2_EXTENDED "Enable extended Classic CAN frames on CAN2" OFF)
option(H7_CAN3_EXTENDED "Enable extended Classic CAN frames on CAN3" OFF)
if(H7_BOARD STREQUAL "GimbalBoard")
    set(H7_APP_GIMBAL ON)
    set(H7_APP_CHASSIS OFF)
    set(H7_APP_SHOOT ON)
elseif(H7_BOARD STREQUAL "ChassisBoard")
    set(H7_APP_GIMBAL OFF)
    set(H7_APP_CHASSIS ON)
    set(H7_APP_SHOOT OFF)
endif()

set(H7_GIMBAL_TASK_DEVICE_SOURCES
    User_File/Task/TransportTask.cpp
    User_File/Task/TIM_1ms_Task.cpp
    User_File/Task/BMI088_Task.cpp
    User_File/Task/StorageTask.cpp
    User_File/Device/Peripheral/Motor/DMmotor/dmmotor.cpp
    User_File/Device/Peripheral/Remote/remote_control.c
    User_File/Device/Peripheral/Remote/sbus.cpp
    User_File/Device/Peripheral/Remote/wfly.cpp)
set(H7_REFEREE_CORE_SOURCES
    User_File/Device/Peripheral/Referee/referee_daemon.cpp
    User_File/Device/Peripheral/Referee/crc_ref.c
    User_File/Device/Peripheral/Referee/referee_26.c)
set(H7_CHASSIS_DEVICE_SOURCES
    ${H7_REFEREE_CORE_SOURCES}
    User_File/Device/Peripheral/Referee/referee_UI_26.c
    User_File/Device/Peripheral/Referee/referee_ui_sender.c
    User_File/Device/Peripheral/Referee/vtm_26.c)

if(H7_BOARD STREQUAL "SingleBoard")
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE
        User_Config/Board/single_board_config.cpp
        User_Config/Board/board_tasks_single.c
        User_File/Task/InsTask.cpp
        ${H7_GIMBAL_TASK_DEVICE_SOURCES}
        ${H7_CHASSIS_DEVICE_SOURCES}
        User_File/Task/Control_Task.cpp
        User_File/Application/RobotCmd/RobotCmd.cpp
        User_File/Application/Input/remote_input.cpp
        User_File/Application/Input/input_state.cpp
        User_File/Application/Input/source_arbitration.cpp)
elseif(H7_BOARD STREQUAL "GimbalBoard")
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE
        User_Config/Board/gimbal_board_config.cpp
        User_Config/Board/board_tasks_gimbal.c
        ${H7_GIMBAL_TASK_DEVICE_SOURCES}
        User_File/Application/RobotCmd/RobotCmd.cpp)
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE
        User_File/System/Transport/transport_gimbal.cpp
        User_File/Task/Control_Task_Gimbal.cpp
        User_File/Application/Input/remote_input.cpp
        User_File/Application/Input/input_state.cpp
        User_File/Application/Input/source_arbitration.cpp)
else()
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE
        User_Config/Board/chassis_board_config.cpp
        User_Config/Board/board_tasks_chassis.c
        ${H7_CHASSIS_DEVICE_SOURCES}
        User_File/System/Transport/transport_chassis.cpp
        User_File/Task/Control_Task_Chassis.cpp)
endif()

if(H7_BOARD STREQUAL "GimbalBoard")
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE User_File/Device/Peripheral/IMU/hipnuc.cpp)
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE
        User_File/Device/Peripheral/Vision/usb_vision.cpp
        User_File/Application/Input/vision_feedback.cpp)
    target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE User_File/Device/Peripheral/Vision)
    target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE User_File/Device/Peripheral/IMU)
endif()

if(H7_BOARD STREQUAL "GimbalBoard")
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE
        User_File/Application/Input/gimbal_input.cpp
        ${H7_REFEREE_CORE_SOURCES})
    target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
        User_File/Device/Peripheral/IMU
        User_File/Device/Peripheral/Vision)
endif()

if(H7_APP_CLIENT_UI)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
        H7_CLIENT_UI_LOCAL_INPUT=$<NOT:$<STREQUAL:${H7_BOARD},ChassisBoard>>)
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE
        User_File/Application/ClientUI/ClientUI.cpp
        User_File/Application/ClientUI/ClientUI_Capture.cpp)
    if(H7_BOARD STREQUAL "GimbalBoard")
        target_sources(${CMAKE_PROJECT_NAME} PRIVATE ${H7_CHASSIS_DEVICE_SOURCES})
    endif()
endif()

if(H7_APP_GIMBAL)
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE
        User_File/Application/Gimbal/Gimbal.cpp)
endif()
if(H7_APP_CHASSIS)
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE
        User_File/Application/Chassis/Chassis.cpp)
endif()
if(H7_APP_SHOOT)
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE
        User_File/Application/Shoot/Shoot.cpp)
endif()

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
        User_File/Middleware/Algorithm/Basic
        User_File/Middleware/Algorithm/Complex
        User_File/Middleware/Algorithm/DOB
        User_File/Middleware/Algorithm/Filter/EKF
        User_File/Middleware/Algorithm/Filter/Frequency
        User_File/Middleware/Algorithm/Filter/IIR
        User_File/Middleware/Algorithm/Filter/Kalman
        User_File/Middleware/Algorithm/Filter/OneEuro
        User_File/Middleware/Algorithm/Filter/Polynomial
        User_File/Middleware/Algorithm/Filter/VQF
        User_File/Middleware/Algorithm/FSM
        User_File/Middleware/Algorithm/Fuzzy
        User_File/Middleware/Algorithm/Matrix
        User_File/Middleware/Algorithm/PID
        User_File/Middleware/Algorithm/Quaternion
        User_File/Middleware/Algorithm/Queue
        User_File/Middleware/Algorithm/RLS
        User_File/Middleware/Algorithm/Slope
        User_File/Middleware/Algorithm/Trajectory
        User_File/Middleware/Algorithm/SMC
        User_File/Middleware/BSP/ADC
        User_File/Middleware/BSP/SPI
        User_File/System/callback
        User_File/System/Timestamp
        User_File/System/IMU
        User_File/System/Daemon
        User_File/System/MessageCenter
        User_File/System/Transport
        User_Config/Board
        User_File/Device/Onboard/Power
        User_File/Device/Onboard/BMI088
        User_File/Device/Onboard/BMI088/Accel
        User_File/Device/Onboard/BMI088/Gyro
        Middlewares/ST/ARM/DSP/Inc
        User_File/System/Init
        User_File/Task
        User_File/System/debug
        User_File/Middleware/BSP/CAN
        User_File/Middleware/BSP/UART
        User_File/Middleware/BSP/USB
        User_File/Middleware/BSP/OSPI
        User_File/Device/Onboard/W25Q64JV
        User_File/Device/Onboard/Buzzer
        User_File/Device/Onboard/Key
        User_File/Device/Onboard/WS2812
        User_File/Device/Peripheral/EricTool
        User_File/Device/Peripheral/Motor/DMmotor
        User_File/Device/Peripheral/Motor/DJImotor
        User_File/Device/Peripheral/Motor/LKmotor
        User_File/Device/Peripheral/Motor/VESCmotor
        User_File/Middleware/Algorithm/Pulse/
        User_File/Middleware/Algorithm/CRC/
        User_File/Device/Peripheral/Remote/
        User_File/Device/Peripheral/Referee/
        User_File/Application/
        User_File/Application/RobotCmd/
        User_File/Application/Gimbal/
        User_File/Application/Chassis/
        User_File/Application/Shoot/
        User_File/Application/Input/
        User_File/Application/PowerControl/
        User_File/Application/ClientUI/
        User_File/Application/Balance/
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
    BALANCE=1
    GIMBAL=$<BOOL:${H7_APP_GIMBAL}>
    CHASSIS=$<BOOL:${H7_APP_CHASSIS}>
    SHOOT=$<BOOL:${H7_APP_SHOOT}>
    H7_CLIENT_UI=$<BOOL:${H7_APP_CLIENT_UI}>
    H7_REMOTE_WFLY=$<BOOL:${H7_REMOTE_WFLY}>
    H7_CAN1_EXTENDED=$<BOOL:${H7_CAN1_EXTENDED}>
    H7_CAN2_EXTENDED=$<BOOL:${H7_CAN2_EXTENDED}>
    H7_CAN3_EXTENDED=$<BOOL:${H7_CAN3_EXTENDED}>
    H7_HAS_DM_MOTOR=$<NOT:$<STREQUAL:${H7_BOARD},ChassisBoard>>
    H7_GIMBAL_RATE_INPUT=$<STREQUAL:${H7_BOARD},GimbalBoard>
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
    "${CMSIS_DSP_LIBRARY}"
)
