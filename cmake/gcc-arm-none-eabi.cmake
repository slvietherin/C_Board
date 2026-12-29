set(CMAKE_SYSTEM_NAME               Generic)
set(CMAKE_SYSTEM_PROCESSOR          arm)

set(CMAKE_C_COMPILER_FORCED TRUE)
set(CMAKE_CXX_COMPILER_FORCED TRUE)
set(CMAKE_C_COMPILER_ID GNU)
set(CMAKE_CXX_COMPILER_ID GNU)

# Resolve the ST official STM32CubeCLT toolchain first, then fall back to PATH.
set(STM32CubeCLT_ROOT "" CACHE PATH "Root directory of the STM32CubeCLT installation")

set(_stm32clt_hints)
if(STM32CubeCLT_ROOT)
    list(APPEND _stm32clt_hints
        "${STM32CubeCLT_ROOT}"
        "${STM32CubeCLT_ROOT}/GNU-tools-for-STM32/bin"
    )
endif()

if(DEFINED ENV{STM32CLT_PATH} AND NOT "$ENV{STM32CLT_PATH}" STREQUAL "")
    list(APPEND _stm32clt_hints
        "$ENV{STM32CLT_PATH}"
        "$ENV{STM32CLT_PATH}/GNU-tools-for-STM32/bin"
    )
endif()

if(WIN32)
    file(GLOB _stm32clt_default_roots
        "C:/Program Files/STMicroelectronics/STM32Cube/STM32CubeCLT_*"
        "C:/ST/STM32CubeCLT_*"
    )
    foreach(_root IN LISTS _stm32clt_default_roots)
        list(APPEND _stm32clt_hints
            "${_root}"
            "${_root}/GNU-tools-for-STM32/bin"
        )
    endforeach()
endif()

list(REMOVE_DUPLICATES _stm32clt_hints)

find_program(STM32_GCC
    NAMES arm-none-eabi-gcc
    HINTS ${_stm32clt_hints}
)
find_program(STM32_GXX
    NAMES arm-none-eabi-g++
    HINTS ${_stm32clt_hints}
)
find_program(STM32_OBJCOPY
    NAMES arm-none-eabi-objcopy
    HINTS ${_stm32clt_hints}
)
find_program(STM32_SIZE
    NAMES arm-none-eabi-size
    HINTS ${_stm32clt_hints}
)

if(NOT STM32_GCC OR NOT STM32_GXX OR NOT STM32_OBJCOPY OR NOT STM32_SIZE)
    message(FATAL_ERROR
        "STM32CubeCLT GNU toolchain not found. Set STM32CLT_PATH or STM32CubeCLT_ROOT "
        "to your ST official STM32CubeCLT installation directory."
    )
endif()

set(CMAKE_C_COMPILER                ${STM32_GCC})
set(CMAKE_ASM_COMPILER              ${STM32_GCC})
set(CMAKE_CXX_COMPILER              ${STM32_GXX})
set(CMAKE_LINKER                    ${STM32_GXX})
set(CMAKE_OBJCOPY                   ${STM32_OBJCOPY})
set(CMAKE_SIZE                      ${STM32_SIZE})

set(CMAKE_EXECUTABLE_SUFFIX_ASM     ".elf")
set(CMAKE_EXECUTABLE_SUFFIX_C       ".elf")
set(CMAKE_EXECUTABLE_SUFFIX_CXX     ".elf")

set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)

# MCU specific flags
set(TARGET_FLAGS "-mcpu=cortex-m4 -mfpu=fpv4-sp-d16 -mfloat-abi=hard ")

set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} ${TARGET_FLAGS}")
set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -Wall -Wextra -Wpedantic -fdata-sections -ffunction-sections")
if(CMAKE_BUILD_TYPE MATCHES Debug)
    set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -O0 -g3")
endif()
if(CMAKE_BUILD_TYPE MATCHES Release)
    set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -Os -g0")
endif()

set(CMAKE_ASM_FLAGS "${CMAKE_C_FLAGS} -x assembler-with-cpp -MMD -MP")
set(CMAKE_CXX_FLAGS "${CMAKE_C_FLAGS} -fno-rtti -fno-exceptions -fno-threadsafe-statics")

set(CMAKE_C_LINK_FLAGS "${TARGET_FLAGS}")
set(CMAKE_C_LINK_FLAGS "${CMAKE_C_LINK_FLAGS} -T \"${CMAKE_SOURCE_DIR}/STM32F407IGHx_FLASH.ld\"")
set(CMAKE_C_LINK_FLAGS "${CMAKE_C_LINK_FLAGS} --specs=nano.specs")
set(CMAKE_C_LINK_FLAGS "${CMAKE_C_LINK_FLAGS} -Wl,-Map=${CMAKE_PROJECT_NAME}.map -Wl,--gc-sections")
set(CMAKE_C_LINK_FLAGS "${CMAKE_C_LINK_FLAGS} -Wl,--start-group -lc -lm -Wl,--end-group")
set(CMAKE_C_LINK_FLAGS "${CMAKE_C_LINK_FLAGS} -Wl,--print-memory-usage")

set(CMAKE_CXX_LINK_FLAGS "${CMAKE_C_LINK_FLAGS} -Wl,--start-group -lstdc++ -lsupc++ -Wl,--end-group")
