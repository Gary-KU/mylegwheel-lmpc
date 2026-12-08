cmake_minimum_required(VERSION 3.20)

if(NOT DEFINED CMAKE_TOOLCHAIN_FILE)
    set(CMAKE_TOOLCHAIN_FILE "${CMAKE_CURRENT_SOURCE_DIR}/cmake/arm-none-eabi-gcc.cmake"
        CACHE FILEPATH "Default ARM GCC toolchain")
endif()

project(H723_LMPC LANGUAGES C ASM)

set(BUILD_PROFILE "default" CACHE STRING "Firmware profile: default, read-only, lmpc-shadow, leg-pd-left, leg-pd-right")
set_property(CACHE BUILD_PROFILE PROPERTY STRINGS default read-only lmpc-shadow leg-pd-left leg-pd-right)
option(ROBOT_COMMISSIONED_PRESET "Enable pre-commissioned 4015/2808 calibration masks" OFF)

if(BUILD_PROFILE STREQUAL "read-only")
    set(TARGET_OUTPUT_NAME "H723_READ_ONLY")
elseif(BUILD_PROFILE STREQUAL "lmpc-shadow")
    set(TARGET_OUTPUT_NAME "H723_LMPC_SHADOW")
elseif(BUILD_PROFILE STREQUAL "default")
    set(TARGET_OUTPUT_NAME "H723_LMPC")
else()
    string(TOUPPER "${BUILD_PROFILE}" _PROFILE_UPPER)
    string(REPLACE "-" "_" _PROFILE_SAFE "${_PROFILE_UPPER}")
    set(TARGET_OUTPUT_NAME "H723_${_PROFILE_SAFE}")
endif()

set(MCU_FLAGS
    -mcpu=cortex-m7
    -mthumb
    -mfpu=fpv5-sp-d16
    -mfloat-abi=hard
)

set(APP_SOURCES
    Drivers/CMSIS/Device/ST/STM32H7xx/Source/Templates/gcc/startup_stm32h723xx.s
    Core/Src/main.c
    Core/Src/stm32h7xx_it.c
    Core/Src/stm32h7xx_hal_msp.c
    Core/Src/stm32h7xx_hal_timebase_tim.c
    Core/Src/system_stm32h7xx.c
    App/Tasks/Src/wheel_leg_task.c
    App/Tasks/Src/wheel_leg_observer.c
    App/Tasks/Src/wheel_leg_safety.c
    App/Tasks/Src/wheel_leg_standup.c
    App/Tasks/Src/wheel_leg_balance.c
    App/Tasks/Src/wheel_leg_vmc.c
    App/Tasks/Src/wheel_leg_trace.c
    App/Tasks/Src/can_task.c
    App/Tasks/Src/imu_task.c
    App/Services/Src/motor_foc.c
    App/Services/Src/motor_command.c
    App/Services/Src/joint_calibration.c
    App/Services/Src/board_feedback.c
    App/Services/Src/sbus_receiver.c
    App/Services/Src/robot_telemetry_service.c
    App/Services/Src/cpu_temperature.c
    App/Services/Src/cpu_temperature_adc.c
    App/Protocol/Src/ano_v7.c
    App/Protocol/Src/robot_motion_command.c
    App/Protocol/Src/robot_telemetry.c
    App/Protocol/Src/sbus_decoder.c
    App/Protocol/Src/sbus_sticks.c
    BSP/Peripherals/Src/bsp_fdcan.c
    BSP/Peripherals/Src/bsp_fdcan_deadline.c
    BSP/Peripherals/Src/bsp_sbus.c
    BSP/Peripherals/Src/bsp_spi.c
    BSP/Peripherals/Src/bsp_telemetry_uart.c
    BSP/Peripherals/Src/bsp_tim.c
    BSP/BMI088/Src/bmi088_driver.c
    BSP/BMI088/Src/bmi088_port.c
    BSP/DWT/Src/bsp_dwt.c
    Algorithms/Attitude/Src/mahony_ahrs.c
    Algorithms/PID/Src/pid.c
    Control/WheelLeg/Src/leg_pos.c
    Control/WheelLeg/Src/lqr_k.c
    Control/LMPC/Src/lmpc.c
    Control/LMPC/Src/lmpc_control.c
    Control/LMPC/Src/lmpc_tables.c
    USB_DEVICE/App/usb_device.c
    USB_DEVICE/App/usbd_desc.c
    USB_DEVICE/App/usbd_cdc_if.c
    USB_DEVICE/Target/usbd_conf.c
)

set(HAL_AND_MIDDLEWARE_SOURCES
    Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal.c
    Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_adc.c
    Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_adc_ex.c
    Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_cortex.c
    Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_dma.c
    Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_dma_ex.c
    Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_exti.c
    Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_fdcan.c
    Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_flash.c
    Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_flash_ex.c
    Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_gpio.c
    Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_hsem.c
    Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_i2c.c
    Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_i2c_ex.c
    Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_mdma.c
    Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_pcd.c
    Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_pcd_ex.c
    Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_pwr.c
    Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_pwr_ex.c
    Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_rcc.c
    Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_rcc_ex.c
    Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_spi.c
    Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_spi_ex.c
    Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_tim.c
    Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_tim_ex.c
    Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_uart.c
    Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_uart_ex.c
    Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_ll_usb.c
    Middlewares/ST/STM32_USB_Device_Library/Core/Src/usbd_core.c
    Middlewares/ST/STM32_USB_Device_Library/Core/Src/usbd_ctlreq.c
    Middlewares/ST/STM32_USB_Device_Library/Core/Src/usbd_ioreq.c
    Middlewares/ST/STM32_USB_Device_Library/Class/CDC/Src/usbd_cdc.c
    Middlewares/Third_Party/FreeRTOS/Source/croutine.c
    Middlewares/Third_Party/FreeRTOS/Source/event_groups.c
    Middlewares/Third_Party/FreeRTOS/Source/list.c
    Middlewares/Third_Party/FreeRTOS/Source/queue.c
    Middlewares/Third_Party/FreeRTOS/Source/stream_buffer.c
    Middlewares/Third_Party/FreeRTOS/Source/tasks.c
    Middlewares/Third_Party/FreeRTOS/Source/timers.c
    Middlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F/port.c
    Middlewares/Third_Party/FreeRTOS/Source/portable/MemMang/heap_4.c
)

add_executable(${PROJECT_NAME} ${APP_SOURCES} ${HAL_AND_MIDDLEWARE_SOURCES})
set_target_properties(${PROJECT_NAME} PROPERTIES
    OUTPUT_NAME "${TARGET_OUTPUT_NAME}"
    SUFFIX ".elf"
)

target_include_directories(${PROJECT_NAME} PRIVATE
    Core/Inc
    App/Tasks/Inc
    App/Services/Inc
    App/Protocol/Inc
    BSP/Peripherals/Inc
    BSP/BMI088/Inc
    BSP/DWT/Inc
    Algorithms/Attitude/Inc
    Algorithms/PID/Inc
    Control/WheelLeg/Inc
    Control/LMPC/Inc
    USB_DEVICE/App
    USB_DEVICE/Target
    Drivers/STM32H7xx_HAL_Driver/Inc
    Drivers/STM32H7xx_HAL_Driver/Inc/Legacy
    Drivers/CMSIS/Device/ST/STM32H7xx/Include
    Drivers/CMSIS/Include
    Middlewares/ST/STM32_USB_Device_Library/Core/Inc
    Middlewares/ST/STM32_USB_Device_Library/Class/CDC/Inc
    Middlewares/Third_Party/FreeRTOS/Source/include
    Middlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F
)

target_compile_definitions(${PROJECT_NAME} PRIVATE
    USE_PWR_LDO_SUPPLY
    USE_HAL_DRIVER
    STM32H723xx
    ARM_MATH_CM7
    __FPU_PRESENT=1U
    MOTOR_FOC_GROUP_CURRENT=1
)

if(ROBOT_COMMISSIONED_PRESET)
    target_compile_definitions(${PROJECT_NAME} PRIVATE ROBOT_COMMISSIONED_PRESET=1)
endif()

if(BUILD_PROFILE STREQUAL "read-only")
    target_compile_definitions(${PROJECT_NAME} PRIVATE
        ROBOT_DEFAULT_FEEDBACK_ONLY=1
        ROBOT_TELEMETRY_READ_ONLY_BUILD=1
        MOTOR_COMMAND_TX_ENABLED=0
    )
elseif(BUILD_PROFILE STREQUAL "lmpc-shadow")
    target_compile_definitions(${PROJECT_NAME} PRIVATE
        LMPC_SHADOW_BUILD=1
        ROBOT_DEFAULT_FEEDBACK_ONLY=1
        MOTOR_COMMAND_TX_ENABLED=0
    )
elseif(BUILD_PROFILE STREQUAL "leg-pd-left")
    target_compile_definitions(${PROJECT_NAME} PRIVATE ROBOT_LEG_PD_TEST_SIDE=0)
elseif(BUILD_PROFILE STREQUAL "leg-pd-right")
    target_compile_definitions(${PROJECT_NAME} PRIVATE ROBOT_LEG_PD_TEST_SIDE=1)
elseif(BUILD_PROFILE STREQUAL "default")
    target_compile_definitions(${PROJECT_NAME} PRIVATE BALANCE_WHEEL_DOB_ENABLE=1)
else()
    message(FATAL_ERROR "Unsupported BUILD_PROFILE: ${BUILD_PROFILE}")
endif()

target_compile_options(${PROJECT_NAME} PRIVATE
    ${MCU_FLAGS}
    $<$<COMPILE_LANGUAGE:C>:-std=gnu99 -O2 -g3 -ffunction-sections -fdata-sections -fshort-enums -fno-math-errno -Wall -Wextra -Wno-unused-parameter>
    $<$<COMPILE_LANGUAGE:ASM>:-x assembler-with-cpp>
)

set(LINKER_SCRIPT "${CMAKE_CURRENT_SOURCE_DIR}/STM32H723VGTx_FLASH.ld")
set_target_properties(${PROJECT_NAME} PROPERTIES LINK_DEPENDS "${LINKER_SCRIPT}")

target_link_options(${PROJECT_NAME} PRIVATE
    ${MCU_FLAGS}
    -T${LINKER_SCRIPT}
    --specs=nano.specs
    --specs=nosys.specs
    -Wl,--gc-sections
    -Wl,-Map=${CMAKE_CURRENT_BINARY_DIR}/${TARGET_OUTPUT_NAME}.map
)

target_link_libraries(${PROJECT_NAME} PRIVATE m)

add_custom_command(TARGET ${PROJECT_NAME} POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O ihex $<TARGET_FILE:${PROJECT_NAME}> ${CMAKE_CURRENT_BINARY_DIR}/${TARGET_OUTPUT_NAME}.hex
    COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:${PROJECT_NAME}> ${CMAKE_CURRENT_BINARY_DIR}/${TARGET_OUTPUT_NAME}.bin
    COMMAND ${CMAKE_SIZE} --format=berkeley $<TARGET_FILE:${PROJECT_NAME}>
    COMMENT "Generating ${TARGET_OUTPUT_NAME}.hex, ${TARGET_OUTPUT_NAME}.bin, and memory summary"
)
