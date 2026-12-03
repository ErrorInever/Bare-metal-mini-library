cmake_minimum_required(VERSION 3.22)

# 1. Cross-compile
set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_PROCESSOR arm)
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)

set(CMAKE_C_COMPILER arm-none-eabi-gcc)
set(CMAKE_ASM_COMPILER arm-none-eabi-gcc)
set(CMAKE_OBJCOPY arm-none-eabi-objcopy)
set(CMAKE_SIZE arm-none-eabi-size)
set(CMAKE_CXX_COMPILER arm-none-eabi-g++)
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

set(CMAKE_PROJECT_NAME STM32_BMML)
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

project(${CMAKE_PROJECT_NAME} C CXX ASM)

# 1b. Files that come from your STM32 package and are not part of this repository.
#     Fail early with a clear message instead of a cryptic compiler/linker error.
set(BMML_EXTERNAL_FILES
    Core/Src/system_stm32f4xx.c
    startup_stm32f446xx.s
    Core/STM32F446XX_FLASH.ld
    Drivers/CMSIS/Include/core_cm4.h
    Drivers/CMSIS/Device/ST/STM32F4xx/Include/stm32f446xx.h
)
foreach(f IN LISTS BMML_EXTERNAL_FILES)
    if(NOT EXISTS "${CMAKE_SOURCE_DIR}/${f}")
        message(FATAL_ERROR "Missing '${f}'. Copy it from your STM32 package (see README, section Build).")
    endif()
endforeach()

# 2. Flags Cortex-M4
add_compile_options(
    -mcpu=cortex-m4
    -mthumb
    -mfpu=fpv4-sp-d16
    -mfloat-abi=hard
    -Wall
    -fdata-sections
    -ffunction-sections
)

add_executable(${CMAKE_PROJECT_NAME})

# 3. Sources (include assambly startup)
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    Core/Src/main.c
    Core/Src/bmml_utilities.c
    Core/Src/bmml_irq_shared.c
    Core/Src/bmml_dma_shared.c
    Core/Src/bmml_ring_buffer.c
    Core/Src/system_stm32f4xx.c
    startup_stm32f446xx.s
    Drivers/GPIO/gpio.c
    Drivers/GPIO/gpio.cpp
    Drivers/TIMERS/timer.c
    Drivers/DAC/dac.c
    Drivers/ADC/adc.c
    Drivers/I2C/i2c.c
    Drivers/SPI/spi.c
    Drivers/USART/usart.c
)

# 4. Headers
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    Core/Inc/
    Core/Resources/
    Drivers/CMSIS/Include
    Drivers/CMSIS/Device/ST/STM32F4xx/Include
    Drivers/GPIO/
    Drivers/TIMERS/
    Drivers/DAC/
    Drivers/ADC/
    Drivers/I2C/
    Drivers/SPI/
    Drivers/USART/
)

# 5. Defines
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    STM32F446xx
)

# 6. Flags linker and script linker.ld
target_link_options(${CMAKE_PROJECT_NAME} PRIVATE
    -T${CMAKE_SOURCE_DIR}/Core/STM32F446XX_FLASH.ld
    -mcpu=cortex-m4
    -mthumb
    -mfpu=fpv4-sp-d16
    -mfloat-abi=hard
    -specs=nano.specs
    -specs=nosys.specs
    -Wl,--gc-sections
    -Wl,-Map=${CMAKE_PROJECT_NAME}.map
)

# 7. Generate .bin and output the size after build
add_custom_command(TARGET ${CMAKE_PROJECT_NAME} POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O binary ${CMAKE_PROJECT_NAME} ${CMAKE_PROJECT_NAME}.bin
    COMMAND ${CMAKE_SIZE} ${CMAKE_PROJECT_NAME}
)