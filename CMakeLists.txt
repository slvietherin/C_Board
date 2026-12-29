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

set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)

# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME C_Board)


# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Enable CMake support for ASM and C languages
enable_language(C CXX ASM)


# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})


#Uncomment for hardware floating point
add_compile_definitions(ARM_MATH_CM4;ARM_MATH_MATRIX_CHECK;ARM_MATH_ROUNDING;)
add_compile_options(-mfloat-abi=hard -mfpu=fpv4-sp-d16)
add_link_options(-mfloat-abi=hard -mfpu=fpv4-sp-d16)

#Uncomment for software floating point
#add_compile_options(-mfloat-abi=soft)
add_compile_options(-mcpu=cortex-m4 -mthumb -mthumb-interwork)
add_compile_options(-ffunction-sections -fdata-sections -fno-common -fmessage-length=0)

#根据CMake配置文件进行合理编译优化和信息提示
if ("${CMAKE_BUILD_TYPE}" STREQUAL "Release")
    message(STATUS "Maximum optimization for speed")
    add_compile_options(-Ofast)
elseif ("${CMAKE_BUILD_TYPE}" STREQUAL "RelWithDebInfo")
    message(STATUS "Maximum optimization for speed, debug info included")
    add_compile_options(-Ofast -g)
elseif ("${CMAKE_BUILD_TYPE}" STREQUAL "MinSizeRel")
    message(STATUS "Maximum optimization for size")
    add_compile_options(-Os)
else ()
    message(STATUS "Minimal optimization, debug info included")
    add_compile_options(-Og -g)
endif ()
add_compile_options(-Ofast -g)



#用户源文件以及DSP库文件收集
file(GLOB_RECURSE SOURCES_USERS
        "${CMAKE_CURRENT_SOURCE_DIR}/Development_Layer/*.cpp"
        "${CMAKE_CURRENT_SOURCE_DIR}/Development_Layer/*.c"
        "${CMAKE_CURRENT_SOURCE_DIR}/Development_Layer/*.h"
        "${CMAKE_CURRENT_SOURCE_DIR}/Development_Layer/*.hpp"
)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME}
        ${SOURCES_USERS}
)

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths

        Development_Layer/Function_Class/Class_Robot
        Development_Layer/Function_Class/Class_Sampling
        Development_Layer/Function_Class/Class_FSM
        Development_Layer/Function_Class/Class_Slope
        Development_Layer/Function_Class/Class_Timer
        Development_Layer/Function_Class/Class_CRC
        Development_Layer/Driver/CAN
        Development_Layer/Driver/UART
        Development_Layer/Driver/Math
        Development_Layer/Driver/Matrix
        Development_Layer/Driver/ADC
        Development_Layer/Driver/SPI
        Development_Layer/Driver/TIM
        Development_Layer/Driver/LED_and_BUZZER
        Development_Layer/External_Device/DM_IMU
        Development_Layer/External_Device/BMI088
        Development_Layer/External_Device/Referee
        Development_Layer/External_Device/Motor/Motor_DJI
        Development_Layer/External_Device/Motor/Motor_DM
        Development_Layer/External_Device/DR16
        Development_Layer/External_Device/Power_Manage
        Development_Layer/External_Device/G_C_Communicate
        Development_Layer/External_Device/VTM_RX
        Development_Layer/Robot_Control/Controller
        Development_Layer/Robot_control/Filter
        Development_Layer/Robot_Control/Chassis
        Development_Layer/Task/CallBack_Task
        Development_Layer/Task/RTOS_Task
        Development_Layer/User_Debug/Debug_Config
        Development_Layer/User_Debug/VOFA
        Development_Layer/User_Debug/Serial_Debug
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
)
target_link_options(${CMAKE_PROJECT_NAME} PRIVATE -u _printf_float)
# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)
