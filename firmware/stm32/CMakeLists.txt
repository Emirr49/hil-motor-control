cmake_minimum_required(VERSION 3.20)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_PROCESSOR arm)
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)
set(CMAKE_C_COMPILER arm-none-eabi-gcc)
set(CMAKE_ASM_COMPILER arm-none-eabi-gcc)

project(stm32_hil C ASM)

set(DRV "$ENV{HOME}/STM32Cube/F1_Drivers")
set(HAL "${DRV}/stm32f1xx-hal-driver")
set(DEV "${DRV}/cmsis-device-f1")
set(CMS "${DRV}/cmsis-core")

set(CPU_FLAGS "-mcpu=cortex-m3 -mthumb -Wall -Wextra -Og -g -ffunction-sections -fdata-sections")
set(CMAKE_C_FLAGS "${CPU_FLAGS} -std=c11")
set(CMAKE_ASM_FLAGS "${CPU_FLAGS}")
set(CMAKE_EXE_LINKER_FLAGS "-mcpu=cortex-m3 -mthumb -T${CMAKE_SOURCE_DIR}/STM32F103C8_FLASH.ld --specs=nano.specs --specs=nosys.specs -Wl,--gc-sections -lm")

add_executable(stm32_hil.elf
    Src/main.c
    Src/stm32f1xx_it.c
    ${DEV}/Source/Templates/system_stm32f1xx.c
    ${DEV}/Source/Templates/gcc/startup_stm32f103xb.s
    ${HAL}/Src/stm32f1xx_hal.c
    ${HAL}/Src/stm32f1xx_hal_cortex.c
    ${HAL}/Src/stm32f1xx_hal_rcc.c
    ${HAL}/Src/stm32f1xx_hal_rcc_ex.c
    ${HAL}/Src/stm32f1xx_hal_gpio.c
    ${HAL}/Src/stm32f1xx_hal_dma.c
    ${HAL}/Src/stm32f1xx_hal_flash.c
    ${HAL}/Src/stm32f1xx_hal_pwr.c
    ${HAL}/Src/stm32f1xx_hal_tim.c
    ${HAL}/Src/stm32f1xx_hal_tim_ex.c
    ${HAL}/Src/stm32f1xx_hal_uart.c
)

target_compile_definitions(stm32_hil.elf PRIVATE STM32F103xB USE_HAL_DRIVER)
target_include_directories(stm32_hil.elf PRIVATE
    Inc
    ${HAL}/Inc
    ${DEV}/Include
    ${CMS}/CMSIS/Core/Include
)
