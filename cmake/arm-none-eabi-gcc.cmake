# ==============================================================================
# ARM Cortex-M7 (STM32H743) Cross-Compilation Toolchain File for CMake
# ==============================================================================
set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_PROCESSOR arm)

# Avoid host-executable link tests during compiler identification
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)

# Optional toolchain bin directory hint:
#   -DARM_TOOLCHAIN_DIR="C:/Users/.../Arm-GNU-15.2/bin"
#   or environment variable ARM_TOOLCHAIN_DIR
set(ARM_TOOLCHAIN_DIR "${ARM_TOOLCHAIN_DIR}" CACHE PATH "Path to arm-none-eabi toolchain bin directory")
list(APPEND CMAKE_TRY_COMPILE_PLATFORM_VARIABLES ARM_TOOLCHAIN_DIR)

set(_TOOLCHAIN_HINTS "")
if(ARM_TOOLCHAIN_DIR AND NOT "${ARM_TOOLCHAIN_DIR}" STREQUAL "")
    list(APPEND _TOOLCHAIN_HINTS "${ARM_TOOLCHAIN_DIR}" "${ARM_TOOLCHAIN_DIR}/bin")
elseif(DEFINED ENV{ARM_TOOLCHAIN_DIR} AND NOT "$ENV{ARM_TOOLCHAIN_DIR}" STREQUAL "")
    list(APPEND _TOOLCHAIN_HINTS "$ENV{ARM_TOOLCHAIN_DIR}" "$ENV{ARM_TOOLCHAIN_DIR}/bin")
endif()

find_program(ARM_GCC_EXECUTABLE
    NAMES arm-none-eabi-gcc arm-none-eabi-gcc.exe
    HINTS ${_TOOLCHAIN_HINTS}
)
find_program(ARM_GXX_EXECUTABLE
    NAMES arm-none-eabi-g++ arm-none-eabi-g++.exe
    HINTS ${_TOOLCHAIN_HINTS}
)
find_program(ARM_OBJCOPY_EXECUTABLE
    NAMES arm-none-eabi-objcopy arm-none-eabi-objcopy.exe
    HINTS ${_TOOLCHAIN_HINTS}
)
find_program(ARM_SIZE_EXECUTABLE
    NAMES arm-none-eabi-size arm-none-eabi-size.exe
    HINTS ${_TOOLCHAIN_HINTS}
)

if(NOT ARM_GCC_EXECUTABLE)
    message(FATAL_ERROR
        "arm-none-eabi-gcc not found! Add it to PATH or pass -DARM_TOOLCHAIN_DIR=<path-to-bin>.")
endif()

set(CMAKE_C_COMPILER   "${ARM_GCC_EXECUTABLE}")
set(CMAKE_ASM_COMPILER "${ARM_GCC_EXECUTABLE}")
if(ARM_GXX_EXECUTABLE)
    set(CMAKE_CXX_COMPILER "${ARM_GXX_EXECUTABLE}")
endif()

set(CMAKE_OBJCOPY "${ARM_OBJCOPY_EXECUTABLE}" CACHE FILEPATH "arm-none-eabi-objcopy")
set(CMAKE_SIZE    "${ARM_SIZE_EXECUTABLE}"    CACHE FILEPATH "arm-none-eabi-size")

# Never search host root for target libraries/headers
set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_PACKAGE ONLY)
