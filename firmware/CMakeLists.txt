cmake_minimum_required(VERSION 3.20)
set(CMAKE_TOOLCHAIN_FILE ${CMAKE_CURRENT_SOURCE_DIR}/cmake/arm-none-eabi-toolchain.cmake)
project(edgeneuro_firmware C CXX ASM)

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

set(LINKER_SCRIPT ${CMAKE_CURRENT_SOURCE_DIR}/linker/STM32F401RCTx_FLASH.ld)
set(CMAKE_EXE_LINKER_FLAGS
    "-T${LINKER_SCRIPT} -nostartfiles -Wl,--gc-sections -Wl,-Map=${CMAKE_BINARY_DIR}/firmware.map")

# Application start address, after WeAct Studio's pre-flashed HID
# bootloader (first 16KB of Flash) -- must match linker/STM32F401RCTx_FLASH.ld
# and openocd.cfg's flash address.
set(APP_FLASH_ADDRESS 0x08004000)

include(FetchContent)
FetchContent_Declare(
    cmsis_device_f4
    GIT_REPOSITORY https://github.com/STMicroelectronics/cmsis_device_f4.git
    GIT_TAG v2.6.9
)
FetchContent_Populate(cmsis_device_f4)

FetchContent_Declare(
    cmsis_core
    GIT_REPOSITORY https://github.com/STMicroelectronics/cmsis-core.git
    GIT_TAG v5.9.0
)
FetchContent_Populate(cmsis_core)

# Defines <name>, <name>.bin (via objcopy, printing arm-none-eabi-size on
# every build), and a flash_<name> target (openocd, needs ST-Link attached).
function(firmware_add_target name)
    add_executable(${name} ${ARGN})
    target_compile_definitions(${name} PRIVATE STM32F401xC)
    target_include_directories(${name} PRIVATE
        ${cmsis_device_f4_SOURCE_DIR}/Include
        ${cmsis_core_SOURCE_DIR}/Include
        ${CMAKE_CURRENT_SOURCE_DIR}/../include
    )
    target_compile_options(${name} PRIVATE -Os -ffunction-sections -fdata-sections -Wall -Wextra)

    add_custom_command(TARGET ${name} POST_BUILD
        COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:${name}> $<TARGET_FILE:${name}>.bin
        COMMAND ${CMAKE_SIZE} $<TARGET_FILE:${name}>
    )

    add_custom_target(flash_${name}
        COMMAND openocd -f ${CMAKE_CURRENT_SOURCE_DIR}/openocd.cfg
                -c "program $<TARGET_FILE:${name}>.bin ${APP_FLASH_ADDRESS} verify reset exit"
        DEPENDS ${name}
        COMMENT "Flashing ${name} via ST-Link + OpenOCD (needs board connected)"
        VERBATIM
    )
endfunction()

# Proves the toolchain -> flash -> execute path works at all: blinks the PC13
# LED (~1 Hz).
firmware_add_target(blink src/startup.c src/main.c)

# Compiles the real engine (include/edgeneuro/) for this target, unmodified,
# to report its actual Flash/SRAM footprint. No CsvSignalProvider here (it
# needs a filesystem): a minimal stub provider that meets the same
# SignalProvider concept stands in for it.
firmware_add_target(footprint_check src/startup.c src/footprint_check_main.cpp)

# On-target per-tick latency of the same two pipeline configurations the host
# Google Benchmark measures (include/edgeneuro/bench/latency_configs.hpp), with
# the DWT cycle counter. A 64-sample synthetic buffer instead of 256 so the
# 32-channel engine fits in 64 KB SRAM (see the header).
firmware_add_target(pipeline_latency src/startup.c src/pipeline_latency_main.cpp)
target_compile_definitions(pipeline_latency PRIVATE EDGENEURO_BENCH_SAMPLES=64)

# Does NoHeapGuard actually stay at malloc_count == 0 on this target's real
# ARM GCC codegen, not just the host's?
# LED solid ON = pass, fast blink = a real allocation was caught.
firmware_add_target(heap_guard_check
    src/startup.c
    src/no_heap_guard_target.cpp
    src/heap_guard_check_main.cpp
)

# USART2 polling transmit-only (PA2/PA3), isolated from Timer/ADC -- proves
# the UART wiring + register config works on its own, without the
# timer-triggered 1kHz ADC sampling that timer_adc_1khz adds.
firmware_add_target(uart_hello src/startup.c src/uart_hello_main.c)

# ADC1 channel 0 (PA0), software-triggered continuous conversion, polled --
# isolates the ADC from Timer-driven periodic triggering. Reports readings
# over USART2 (the same UART setup as uart_hello).
firmware_add_target(adc_hello src/startup.c src/adc_hello_main.c)

# TIM2 drives ADC1 at a hardware-timed 1kHz rate via TRGO (adc_hello only
# shows that software-triggered ADC reads work, not a timed 1kHz rate).
firmware_add_target(timer_adc_1khz src/startup.c src/timer_adc_1khz_main.c)

# I2C1 (PB6/PB7) polled master driver reading an MPU6050/GY-521, without
# the ComplementaryFilter that complementary_filter_hello adds.
firmware_add_target(i2c_mpu6050_hello src/startup.c src/i2c_mpu6050_hello_main.c)

# The host-tested include/edgeneuro/fusion/complementary_filter.hpp fed with
# real MPU6050 data (the same I2C1 read path as i2c_mpu6050_hello).
firmware_add_target(complementary_filter_hello src/startup.c src/complementary_filter_hello_main.cpp)

# Permanent diagnostic tool (not a bring-up step): scans the full I2C1
# 7-bit address space and reports which addresses ACK. Driven by
# tools/check_hardware_ready.py --i2c-scan -- see that script and this
# target's own file header for why this exists.
firmware_add_target(i2c_bus_scan src/startup.c src/i2c_bus_scan_main.c)

# The EMG half of the control loop (GripStateMachine + SlewRateLimiter) on
# real MyoWare hardware, without the IMUs. See this target's own file
# header.
firmware_add_target(emg_grip_control src/startup.c src/emg_grip_control_main.cpp)

# The product firmware: 1 kHz EMG + two MPU6050s (0x68/0x69) read by a
# non-blocking I2C1 state machine (a blocking 14-byte read takes longer than
# one EMG tick), streaming over USART2 and, when enabled below, driving the
# four MEArm servos. See firmware/README.md.
firmware_add_target(phase3_control_loop src/startup.c src/phase3_control_loop_main.cpp)

# The real-MEArm servo outputs (TIM3 CH1-4 on PA6/PA7/PB0/PB1) are OFF by
# default (2026-09-26 review): flashing phase3_control_loop just to watch the
# MuJoCo model must not also move the physical arm. Turn them on deliberately
# (CI checks the default build has no TIM3 access):
#   cmake -S firmware -B firmware/build-servos -DEDGENEURO_DRIVE_SERVOS=ON
option(EDGENEURO_DRIVE_SERVOS "Drive the 4 MEArm servos from phase3_control_loop" OFF)
if(EDGENEURO_DRIVE_SERVOS)
    target_compile_definitions(phase3_control_loop PRIVATE EDGENEURO_DRIVE_SERVOS=1)
    # Which servos follow the sensors, the others hold rest (2026-09-28: one at a time to find a bad servo / weak
    # supply): bit0 base, bit1 shoulder, bit2 elbow, bit3 claw. e.g. -DEDGENEURO_SERVO_MASK=2 = shoulder only.
    set(EDGENEURO_SERVO_MASK "15" CACHE STRING "servos that follow the sensors (bit0 base .. bit3 claw)")
    target_compile_definitions(phase3_control_loop PRIVATE EDGENEURO_SERVO_MASK=${EDGENEURO_SERVO_MASK})
endif()

# 50Hz hobby-servo PWM on PA6 (TIM3_CH1), sweeping the pulse width so a
# single servo can be seen to move end to end; separate from the product
# firmware's servo outputs.
firmware_add_target(servo_pwm_test src/startup.c src/servo_pwm_test_main.c)

# Interactive follow-up to servo_pwm_test -- nudges the same
# PA6/TIM3_CH1 PWM pulse width up/down by UART command ('+'/'-') so a
# servo's real safe range can be found by ear/eye instead of guessed.
firmware_add_target(servo_limit_finder src/startup.c src/servo_limit_finder_main.c)

# Drives all 4 of TIM3's PWM channels (PA6/PA7/PB0/PB1) at once,
# one MEArm servo per channel (base/shoulder/elbow/claw, bottom-to-top --
# see the file's own header comment for why that's the assignment).
# Moves one channel at a time so a miswired channel shows up as "this one
# servo didn't move," not 4 servos moving with no way to tell which is
# wrong.
firmware_add_target(servo_pwm_4ch_test src/startup.c src/servo_pwm_4ch_test_main.c)

# Interactive 4-channel follow-up -- send '1'-'4' over UART to
# select a mounted servo (base/shoulder/elbow/claw), then '+'/'-' to find
# ITS real usable range once actually mounted on the assembled MEArm (the
# linkage geometry caps this well below the bare servo's own limit).
firmware_add_target(servo_limit_finder_4ch src/startup.c src/servo_limit_finder_4ch_main.c)
