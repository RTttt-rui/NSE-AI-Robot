cmake_minimum_required(VERSION 3.16)
# 指定编译平台/架构与语言标准, 推荐指定Ninja为构建工具,可以加快编译速度(相比make)
set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_PROCESSOR arm)
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)
# 指定工具链
set(CMAKE_C_COMPILER_FORCED TRUE) # skip compiler test
set(CMAKE_CXX_COMPILER_FORCED TRUE)
set(CMAKE_C_COMPILER arm-none-eabi-gcc)
set(CMAKE_ASM_COMPILER arm-none-eabi-gcc)
set(CMAKE_CXX_COMPILER arm-none-eabi-g++)
set(CMAKE_OBJCOPY arm-none-eabi-objcopy)
set(CMAKE_OBJDUMP arm-none-eabi-objdump)
set(SIZE arm-none-eabi-size)
set(CMAKE_AR arm-none-eabi-ar)
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
add_compile_options($<$<COMPILE_LANGUAGE:CXX>:-fno-exceptions> $<$<COMPILE_LANGUAGE:CXX>:-fno-rtti>)
include_directories("${CMAKE_CURRENT_LIST_DIR}/../common/board_link")
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# 指定工程名称和语言类型
project(basic_framework C CXX ASM)

# 留空使用rtt_monitor_config.h默认选择；独立构建可用-DRTT_MONITOR_MODE=0..5覆盖。
set(RTT_MONITOR_MODE "" CACHE STRING "Lower RTT monitor: 0=off,1=navigation,2=wheel,3=all wheels,4=yaw,5=navigation link")
if(NOT RTT_MONITOR_MODE STREQUAL "")
    if(NOT RTT_MONITOR_MODE MATCHES "^[0-5]$")
        message(FATAL_ERROR "RTT_MONITOR_MODE must be empty or an integer between 0 and 5")
    endif()
    add_compile_definitions(RTT_MONITOR_MODE=${RTT_MONITOR_MODE})
endif()

# 选择构建类型
set(CMAKE_BUILD_TYPE Debug) # Debug Release RelWithDebInfo MinSizeRel

# board specific settings, arch/fpu/instruction
set(MCU_FLAGS -mcpu=cortex-m4 -mthumb -mthumb-interwork -mfloat-abi=hard -mfpu=fpv4-sp-d16)
set(LINKER_SCRIPT "${CMAKE_SOURCE_DIR}/STM32F407IGHx_FLASH.ld") # 指定链接脚本
set(DSP_NAME "libCMSISDSP.a") # 指定DSP库名称
link_directories(${CMAKE_SOURCE_DIR}/Middlewares/ST/ARM/DSP/Lib)

# Generic compiler settings for optimization and basic link lib
add_compile_options(-pipe ${MCU_FLAGS} -Wall -Werror -fmessage-length=0 # basic options
                    -ffunction-sections -fdata-sections -fno-common # optimize options
                    )
add_link_options(-pipe ${MCU_FLAGS} -T${LINKER_SCRIPT} -Wl,--no-warn-rwx-segments # close RWX warning
                 -lm -lc -lnosys # lib options
                 -Wl,--gc-sections -flto -specs=nano.specs -specs=nosys.specs # optimize options
                 -Wl,-Map=${PROJECT_BINARY_DIR}/${PROJECT_NAME}.map -Wl,--cref -Wl,--print-memory-usage # map options
                 ) # if your executable is too large , try option '-s' to strip symbols

# add_compile_definitions() works for compile stage
# while add_definitions() works for both compile and link stage
add_definitions(
    -DUSE_HAL_DRIVER
    -DSTM32F407xx
    -DARM_MATH_CM4
    ) # need -D<macro> to define macro

# add inc
# 递归包含头文件的函数
function(include_sub_directories_recursively root_dir)
    if (IS_DIRECTORY ${root_dir})               # 当前路径是一个目录吗，是的话就加入到包含目录
        message("include dir: " ${root_dir})
        include_directories(${root_dir})
    endif()

    file(GLOB ALL_SUB RELATIVE ${root_dir} ${root_dir}/*) # 获得当前目录下的所有文件，让如ALL_SUB列表中
    foreach(sub ${ALL_SUB})
        if (IS_DIRECTORY ${root_dir}/${sub})
            include_sub_directories_recursively(${root_dir}/${sub}) # 对子目录递归调用，包含
        endif()
    endforeach()
endfunction()
include_sub_directories_recursively(${CMAKE_SOURCE_DIR}/Drivers)
include_sub_directories_recursively(${CMAKE_SOURCE_DIR}/Middlewares)
include_sub_directories_recursively(${CMAKE_SOURCE_DIR}/bsp)
include_sub_directories_recursively(${CMAKE_SOURCE_DIR}/modules)
include_sub_directories_recursively(${CMAKE_SOURCE_DIR}/application)
include_sub_directories_recursively(${CMAKE_SOURCE_DIR}/Inc)

# add source, only surfix .c
file(GLOB_RECURSE SOURCES
    "Drivers/*.c"
    "Src/*.c"
    "Middlewares/*.c"
    "bsp/*.c"
    "modules/*.c"
    "application/*.c"
)

# 共用CAN2协议/传输仅维护一份；两板明确引用同一源文件。
list(APPEND SOURCES
    "${CMAKE_CURRENT_LIST_DIR}/../common/board_link/board_protocol.c"
    "${CMAKE_CURRENT_LIST_DIR}/../common/board_link/board_link.c"
    "${CMAKE_CURRENT_LIST_DIR}/../common/board_link/runtime_support.c")
list(APPEND SOURCES
    "${CMAKE_CURRENT_LIST_DIR}/modules/powercontrol/power_manager.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/modules/powercontrol/power_manager_api.cpp")

# 汇编文件路径
# ENABLE_LANGUAGE(ASM)
set(ASM_SOURCES
    startup_stm32f407xx.s
    Middlewares/Third_Party/SEGGER/RTT/SEGGER_RTT_ASM_ARMv7M.s
    )
set_source_files_properties(${ASM_SOURCES} PROPERTIES COMPILE_FLAGS "-x assembler-with-cpp")

# Build types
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
    add_compile_options(-Og -g -gdwarf-2)
    add_definitions(-DESC_DEBUG) # ESC Debug
endif ()

# build binary and hex file
add_executable(${PROJECT_NAME}.elf  ${SOURCES} ${ASM_SOURCES} ${LINKER_SCRIPT})
target_link_libraries(${PROJECT_NAME}.elf ${DSP_NAME} stdc++ m) # link DSP lib and math lib

add_custom_command(
    TARGET ${PROJECT_NAME}.elf POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -Oihex $<TARGET_FILE:${PROJECT_NAME}.elf> ${PROJECT_BINARY_DIR}/${PROJECT_NAME}.hex
    COMMAND ${CMAKE_OBJCOPY} -Obinary $<TARGET_FILE:${PROJECT_NAME}.elf> ${PROJECT_BINARY_DIR}/${PROJECT_NAME}.bin
    COMMENT "Building hex & bin file..."
    COMMENT "EXCUTABLE SIZE:"
    COMMAND ${SIZE} ${PROJECT_NAME}.elf
  )

# NSE_LEGACY_SNAPSHOT_6D6860F_BEGIN
# 历史完整CMake配置：提交6d6860f；保留原语言/源列表/链接选项，仅供对照。
# 停用原因：当前CAN2共用模块及下板C++功率管理需要上方的新构建配置；当前生效配置位于本留存区之前。
# 旧版 | cmake_minimum_required(VERSION 3.16)
# 旧版 | # 指定编译平台/架构与语言标准, 推荐指定Ninja为构建工具,可以加快编译速度(相比make)
# 旧版 | set(CMAKE_SYSTEM_NAME Generic)
# 旧版 | set(CMAKE_SYSTEM_PROCESSOR arm)
# 旧版 | set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)
# 旧版 | # 指定工具链
# 旧版 | set(CMAKE_C_COMPILER_FORCED TRUE) # skip compiler test
# 旧版 | set(CMAKE_CXX_COMPILER_FORCED TRUE)
# 旧版 | set(CMAKE_C_COMPILER arm-none-eabi-gcc)
# 旧版 | set(CMAKE_ASM_COMPILER arm-none-eabi-gcc)
# 旧版 | set(CMAKE_OBJCOPY arm-none-eabi-objcopy)
# 旧版 | set(CMAKE_OBJDUMP arm-none-eabi-objdump)
# 旧版 | set(SIZE arm-none-eabi-size)
# 旧版 | set(CMAKE_AR arm-none-eabi-ar)
# 旧版 | set(CMAKE_C_STANDARD 11)
# 旧版 | set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
# 旧版 |
# 旧版 | # 指定工程名称和语言类型
# 旧版 | project(basic_framework C ASM)
# 旧版 |
# 旧版 | # 选择构建类型
# 旧版 | set(CMAKE_BUILD_TYPE Debug) # Debug Release RelWithDebInfo MinSizeRel
# 旧版 |
# 旧版 | # board specific settings, arch/fpu/instruction
# 旧版 | set(MCU_FLAGS -mcpu=cortex-m4 -mthumb -mthumb-interwork -mfloat-abi=hard -mfpu=fpv4-sp-d16)
# 旧版 | set(LINKER_SCRIPT "${CMAKE_SOURCE_DIR}/STM32F407IGHx_FLASH.ld") # 指定链接脚本
# 旧版 | set(DSP_NAME "libCMSISDSP.a") # 指定DSP库名称
# 旧版 | link_directories(${CMAKE_SOURCE_DIR}/Middlewares/ST/ARM/DSP/Lib)
# 旧版 |
# 旧版 | # Generic compiler settings for optimization and basic link lib
# 旧版 | add_compile_options(-pipe ${MCU_FLAGS} -Wall -Werror -fmessage-length=0 # basic options
# 旧版 |                     -ffunction-sections -fdata-sections -fno-common # optimize options
# 旧版 |                     )
# 旧版 | add_link_options(-pipe ${MCU_FLAGS} -T${LINKER_SCRIPT} -Wl,--no-warn-rwx-segments # close RWX warning
# 旧版 |                  -lm -lc -lnosys # lib options
# 旧版 |                  -Wl,--gc-sections -flto -specs=nano.specs -specs=nosys.specs # optimize options
# 旧版 |                  -Wl,-Map=${PROJECT_BINARY_DIR}/${PROJECT_NAME}.map -Wl,--cref -Wl,--print-memory-usage # map options
# 旧版 |                  ) # if your executable is too large , try option '-s' to strip symbols
# 旧版 |
# 旧版 | # add_compile_definitions() works for compile stage
# 旧版 | # while add_definitions() works for both compile and link stage
# 旧版 | add_definitions(
# 旧版 |     -DUSE_HAL_DRIVER
# 旧版 |     -DSTM32F407xx
# 旧版 |     -DARM_MATH_CM4
# 旧版 |     ) # need -D<macro> to define macro
# 旧版 |
# 旧版 | # add inc
# 旧版 | # 递归包含头文件的函数
# 旧版 | function(include_sub_directories_recursively root_dir)
# 旧版 |     if (IS_DIRECTORY ${root_dir})               # 当前路径是一个目录吗，是的话就加入到包含目录
# 旧版 |         message("include dir: " ${root_dir})
# 旧版 |         include_directories(${root_dir})
# 旧版 |     endif()
# 旧版 |
# 旧版 |     file(GLOB ALL_SUB RELATIVE ${root_dir} ${root_dir}/*) # 获得当前目录下的所有文件，让如ALL_SUB列表中
# 旧版 |     foreach(sub ${ALL_SUB})
# 旧版 |         if (IS_DIRECTORY ${root_dir}/${sub})
# 旧版 |             include_sub_directories_recursively(${root_dir}/${sub}) # 对子目录递归调用，包含
# 旧版 |         endif()
# 旧版 |     endforeach()
# 旧版 | endfunction()
# 旧版 | include_sub_directories_recursively(${CMAKE_SOURCE_DIR}/Drivers)
# 旧版 | include_sub_directories_recursively(${CMAKE_SOURCE_DIR}/Middlewares)
# 旧版 | include_sub_directories_recursively(${CMAKE_SOURCE_DIR}/bsp)
# 旧版 | include_sub_directories_recursively(${CMAKE_SOURCE_DIR}/modules)
# 旧版 | include_sub_directories_recursively(${CMAKE_SOURCE_DIR}/application)
# 旧版 | include_sub_directories_recursively(${CMAKE_SOURCE_DIR}/Inc)
# 旧版 |
# 旧版 | # add source, only surfix .c
# 旧版 | file(GLOB_RECURSE SOURCES
# 旧版 |     "Drivers/*.c"
# 旧版 |     "Src/*.c"
# 旧版 |     "Middlewares/*.c"
# 旧版 |     "bsp/*.c"
# 旧版 |     "modules/*.c"
# 旧版 |     "application/*.c"
# 旧版 | )
# 旧版 |
# 旧版 | # 汇编文件路径
# 旧版 | # ENABLE_LANGUAGE(ASM)
# 旧版 | set(ASM_SOURCES
# 旧版 |     startup_stm32f407xx.s
# 旧版 |     Middlewares/Third_Party/SEGGER/RTT/SEGGER_RTT_ASM_ARMv7M.s
# 旧版 |     )
# 旧版 | set_source_files_properties(${ASM_SOURCES} PROPERTIES COMPILE_FLAGS "-x assembler-with-cpp")
# 旧版 |
# 旧版 | # Build types
# 旧版 | if ("${CMAKE_BUILD_TYPE}" STREQUAL "Release")
# 旧版 |     message(STATUS "Maximum optimization for speed")
# 旧版 |     add_compile_options(-Ofast)
# 旧版 | elseif ("${CMAKE_BUILD_TYPE}" STREQUAL "RelWithDebInfo")
# 旧版 |     message(STATUS "Maximum optimization for speed, debug info included")
# 旧版 |     add_compile_options(-Ofast -g)
# 旧版 | elseif ("${CMAKE_BUILD_TYPE}" STREQUAL "MinSizeRel")
# 旧版 |     message(STATUS "Maximum optimization for size")
# 旧版 |     add_compile_options(-Os)
# 旧版 | else ()
# 旧版 |     message(STATUS "Minimal optimization, debug info included")
# 旧版 |     add_compile_options(-Og -g -gdwarf-2)
# 旧版 |     add_definitions(-DESC_DEBUG) # ESC Debug
# 旧版 | endif ()
# 旧版 |
# 旧版 | # build binary and hex file
# 旧版 | add_executable(${PROJECT_NAME}.elf  ${SOURCES} ${ASM_SOURCES} ${LINKER_SCRIPT})
# 旧版 | target_link_libraries(${PROJECT_NAME}.elf ${DSP_NAME} m) # link DSP lib and math lib
# 旧版 |
# 旧版 | add_custom_command(
# 旧版 |     TARGET ${PROJECT_NAME}.elf POST_BUILD
# 旧版 |     COMMAND ${CMAKE_OBJCOPY} -Oihex $<TARGET_FILE:${PROJECT_NAME}.elf> ${PROJECT_BINARY_DIR}/${PROJECT_NAME}.hex
# 旧版 |     COMMAND ${CMAKE_OBJCOPY} -Obinary $<TARGET_FILE:${PROJECT_NAME}.elf> ${PROJECT_BINARY_DIR}/${PROJECT_NAME}.bin
# 旧版 |     COMMENT "Building hex & bin file..."
# 旧版 |     COMMENT "EXCUTABLE SIZE:"
# 旧版 |     COMMAND ${SIZE} ${PROJECT_NAME}.elf
# 旧版 |   )
# NSE_LEGACY_SNAPSHOT_6D6860F_END
