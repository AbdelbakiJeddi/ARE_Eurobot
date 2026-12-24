cmake_minimum_required(VERSION 3.20)

# Default to the ARM toolchain unless the caller picked one (host tests do).
if(NOT CMAKE_TOOLCHAIN_FILE)
  set(CMAKE_TOOLCHAIN_FILE ${CMAKE_CURRENT_SOURCE_DIR}/cmake/arm-none-eabi.cmake)
endif()

project(stm32f407_robot_control C ASM)

set(CMAKE_C_STANDARD 11)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_C_FLAGS_RELEASE "-O2")
set(CMAKE_C_FLAGS_DEBUG "-Og -g3")

set(VENDOR ${CMAKE_CURRENT_SOURCE_DIR}/vendor)

set(HAL_SOURCES
  ${VENDOR}/HAL/Src/stm32f4xx_hal.c
  ${VENDOR}/HAL/Src/stm32f4xx_hal_cortex.c
  ${VENDOR}/HAL/Src/stm32f4xx_hal_dma.c
  ${VENDOR}/HAL/Src/stm32f4xx_hal_dma_ex.c
  ${VENDOR}/HAL/Src/stm32f4xx_hal_flash.c
  ${VENDOR}/HAL/Src/stm32f4xx_hal_flash_ex.c
  ${VENDOR}/HAL/Src/stm32f4xx_hal_gpio.c
  ${VENDOR}/HAL/Src/stm32f4xx_hal_pwr.c
  ${VENDOR}/HAL/Src/stm32f4xx_hal_pwr_ex.c
  ${VENDOR}/HAL/Src/stm32f4xx_hal_rcc.c
  ${VENDOR}/HAL/Src/stm32f4xx_hal_rcc_ex.c
  ${VENDOR}/HAL/Src/stm32f4xx_hal_tim.c
  ${VENDOR}/HAL/Src/stm32f4xx_hal_tim_ex.c
)

set(APP_SOURCES
  Core/Src/main.c
  Core/Src/board.c
  Core/Src/robot.c
  Core/Src/pid_v1.c
  Core/Src/stm32f4xx_it.c
  Core/Src/syscalls.c
  ${VENDOR}/CMSIS/Device/Source/system_stm32f4xx.c
  ${VENDOR}/CMSIS/Device/Source/startup_stm32f407xx.s
)

add_executable(${PROJECT_NAME}.elf ${APP_SOURCES} ${HAL_SOURCES})

target_compile_definitions(${PROJECT_NAME}.elf PRIVATE STM32F407xx USE_HAL_DRIVER)

target_include_directories(${PROJECT_NAME}.elf PRIVATE
  Core/Inc
  ${VENDOR}/HAL/Inc
  ${VENDOR}/CMSIS/Include
  ${VENDOR}/CMSIS/Device/Include
)

target_compile_options(${PROJECT_NAME}.elf PRIVATE
  $<$<COMPILE_LANGUAGE:C>:-Wall -Wextra>
)
# Vendor HAL is not ours: keep its warnings quiet.
set_source_files_properties(${HAL_SOURCES} PROPERTIES COMPILE_OPTIONS "-w")

target_link_options(${PROJECT_NAME}.elf PRIVATE
  -T${CMAKE_CURRENT_SOURCE_DIR}/STM32F407VGTx_FLASH.ld
  -Wl,-Map=${PROJECT_NAME}.map
)
target_link_libraries(${PROJECT_NAME}.elf PRIVATE m)

add_custom_command(TARGET ${PROJECT_NAME}.elf POST_BUILD
  COMMAND ${CMAKE_OBJCOPY} -O binary ${PROJECT_NAME}.elf ${PROJECT_NAME}.bin
  COMMAND ${CMAKE_OBJCOPY} -O ihex ${PROJECT_NAME}.elf ${PROJECT_NAME}.hex
  COMMAND ${CMAKE_SIZE} ${PROJECT_NAME}.elf
)
