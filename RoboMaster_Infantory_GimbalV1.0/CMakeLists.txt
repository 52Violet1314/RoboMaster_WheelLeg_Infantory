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
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)


# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME Robomaster_Infantary_Top)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C CXX ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add user sources to executable
file(GLOB_RECURSE BSP_SRCS CONFIGURE_DEPENDS "BSP/*.c" "BSP/*.cpp")
file(GLOB_RECURSE HARDWARE_SRCS CONFIGURE_DEPENDS "HardWare/*.c" "HardWare/*.cpp")
file(GLOB_RECURSE ALGORITHM_SRCS CONFIGURE_DEPENDS "Algorithm/src/*.c" "Algorithm/src/*.cpp")
file(GLOB_RECURSE APP_SRCS CONFIGURE_DEPENDS "APP/src/*.c" "APP/src/*.cpp" "APP/APP_Task/src/*.c" "APP/APP_Task/src/*.cpp")
file(GLOB_RECURSE REFEREE_2027_SRCS CONFIGURE_DEPENDS "APP/Referee_2027/src/*.c")

target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    ${BSP_SRCS}
    ${HARDWARE_SRCS}
    ${ALGORITHM_SRCS}
    ${APP_SRCS}
    ${REFEREE_2027_SRCS}
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    BSP
    HardWare
    Algorithm/inc
    APP/inc
    APP/APP_Task/inc
    APP/Referee_2027/inc
    Drivers/CMSIS/DSP/Include
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
set(CMSIS_DSP_LIB ${CMAKE_SOURCE_DIR}/Drivers/CMSIS/DSP/Lib/GCC)

target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx
    ${CMSIS_DSP_LIB}/libarm_cortexM7lfsp_math.a

    # Add user defined libraries
)
