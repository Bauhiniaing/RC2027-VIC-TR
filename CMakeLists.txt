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
set(CMAKE_PROJECT_NAME H7_TR)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here
    User/bsp/bsp_fdcan.c
    User/bsp/bsp_usb_printf.c
    User/bsp/bsp_crsf.c
    User/bsp/bsp_photo.c
    User/bsp/bsp_servo.c
    User/bsp/bsp_lcd_key.c
    User/motor/dji_motor.c
    User/motor/motor_cfg.c
    User/motor/vesc.c
    User/app/app_main.c
    User/app/app_p1.c
    User/app/app_chassis.c
    User/app/vofa.c
    User/app/ui_lcd.c
    User/app/steer_home.c
    User/app/steer_test.c
    User/app/arm_kin.c
    User/app/arm.c
    User/control/pid.c
    User/control/motor_ctrl.c
    User/lcd/lcd.c
    User/imu/bsp_imu.c
    User/imu/imu_uart.c
    User/imu/hipnuc_decoder.c
    User/imu/hipnuc_data.c
    User/dm_motor/DM_Motor.c
    User/dm_motor/bsp_can_dm.c
    User/unitree/unitree_motor.c
    User/robstride/robstride.c
    User/robstride/rs_test.c
    User/robstride/rs_rc.c
    User/swerve_c/swerve_kinematics.c
    User/swerve_c/swerve_chassis.c
    User/swerve_c/swerve_hw_adapter.c
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
    User/bsp
    User/motor
    User/app
    User/control
    User/lcd
    User/imu
    User/dm_motor
    User/unitree
    User/robstride
    User/swerve_c
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# printf 支持 %f（newlib-nano 默认不支持浮点打印）
target_link_options(${CMAKE_PROJECT_NAME} PRIVATE -u _printf_float)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)

# 编译后额外生成 .hex（J-Link 烧录用）
add_custom_command(TARGET ${CMAKE_PROJECT_NAME} POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O ihex $<TARGET_FILE:${CMAKE_PROJECT_NAME}> ${CMAKE_PROJECT_NAME}.hex
    COMMENT "Generating ${CMAKE_PROJECT_NAME}.hex"
)
