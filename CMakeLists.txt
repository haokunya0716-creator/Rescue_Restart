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

# Set the project name
set(CMAKE_PROJECT_NAME intelligent_rescue)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})
option(RESCUE_MANUAL_CONTROL "Build the USART1 manual driving firmware" OFF)
option(RESCUE_VIO_SAFE_TEST "Build the USART2 VIO safe-zone route test firmware" OFF)

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME}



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
        MyLib/Inc/button.h
        MyLib/Inc/pid.h
        MyLib/Inc/qmath.h
        MyLib/Inc/si2c.h
        MyLib/Inc/task.h

        MyLib/Src/button.c
        MyLib/Src/pid.c
        MyLib/Src/qmath.c
        MyLib/Src/si2c.c

        User_gx/Inc/app_button.h
        User_gx/Inc/app_encoder.h
        User_gx/Inc/app_pwm.h
        User_gx/Inc/app_usart.h
        User_gx/Inc/gx_delay.h
        User_gx/Inc/JY901S.h

        User_gx/Src/app_button.c
        User_gx/Src/app_encoder.c
        User_gx/Src/app_pwm.c
        User_gx/Src/app_usart.c
        User_gx/Src/app_uart_rx.c
        User_gx/Src/gx_delay.c
        User_gx/Src/JY901S.c
        User_gx/Src/irqHandlers.c

        User_gx/App_Motor/app_motor.c
        User_gx/App_Motor/app_motor.h

        User_gx/App_Motor/app_speed.c
        User_gx/App_Motor/app_speed.h

        User_gx/App_Servo/app_servo.c
        User_gx/App_Servo/app_servo.h

        User_gx/App_LinePID/app_line_pid.c
        User_gx/App_LinePID/app_line_pid.h

        User_gx/App_Protocol/rescue_protocol.c
        User_gx/App_Protocol/rescue_usart2.c

        MyLib/DRV8701/drv8701.c
        MyLib/DRV8701/drv8701.h

        App_Task/App_Task.c
        App_Task/App_Task.h
        App_Task/App_Assist.c
        App_Task/App_Assist.h
        App_Task/App_BlockTrack.c
        App_Task/App_BlockTrack.h
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
        User_gx
        User_gx/Inc
        User_gx/Src
        User_gx/App_LinePID
        User_gx/App_Motor
        User_gx/App_Servo
        User_gx/App_Protocol
        MyLib
        MyLib/Inc
        MyLib/Src
        MyLib/DRV8701
        App_Task

)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
)

target_sources(${CMAKE_PROJECT_NAME} PRIVATE User_gx/App_Manual/app_manual.c)
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE User_gx/App_Manual)

if(RESCUE_MANUAL_CONTROL)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE RESCUE_MANUAL_CONTROL)
endif()

if(RESCUE_VIO_SAFE_TEST)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
        RESCUE_MODE=RESCUE_MODE_VIO_SAFE_TEST HAL_RNG_MODULE_ENABLED)
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE
        App_Task/VioSafeTest/App_VioSafeTest.c
        Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_rng.c)
endif()

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

add_library(app_orange_crowd STATIC
    App_Task/App_OrangeCrowd.c
    App_Task/App_OrangeCrowd.h
)
target_include_directories(app_orange_crowd PRIVATE User_gx/App_Protocol)

add_library(app_block_crowd STATIC
    App_Task/App_BlockCrowd.c
    App_Task/App_BlockCrowd.h
)
target_include_directories(app_block_crowd PUBLIC App_Task User_gx/App_Protocol)
target_include_directories(app_block_crowd PRIVATE User_gx/App_Motor User_gx/App_Servo User_gx/Inc MyLib/Inc)
target_link_libraries(app_block_crowd PRIVATE stm32cubemx app_orange_crowd)

# 保留独立判定函数及其引用的阈值，供 Debug ELF 中的 Ozone 调参使用。
target_link_options(${CMAKE_PROJECT_NAME} PRIVATE
    "$<$<CONFIG:Debug>:LINKER:--undefined=App_Is_Block_Pair_Crowded>"
)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx
    app_block_crowd

    # Add user defined libraries
)
# 启用浮点数支持
set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -u _printf_float")
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -u _printf_float")
set(CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} -u _printf_float -u _printf_long_long")
