cmake_minimum_required(VERSION 3.20)

project(minorcv
    VERSION 0.3.1
    LANGUAGES C ASM
)

find_package(Python3 REQUIRED COMPONENTS Interpreter)

# ------------------------------------------------------------------------------
# Backend selection: RENODE (default) or STM32H7_HW
# ------------------------------------------------------------------------------
set(TARGET_BACKEND "RENODE" CACHE STRING "Target hardware backend: RENODE or STM32H7_HW")
set_property(CACHE TARGET_BACKEND PROPERTY STRINGS RENODE STM32H7_HW)

string(TOUPPER "${TARGET_BACKEND}" TARGET_BACKEND_UPPER)

if(TARGET_BACKEND_UPPER STREQUAL "RENODE")
    set(TARGET_MACRO "TARGET_RENODE=1")
    set(PORT_SOURCES
        ports/renode/board_renode.c
        ports/renode/renode_csi.c
        ports/renode/lcd_stub.c
        ports/renode/storage_renode.c
        ports/renode/hw_io_renode.c
        ports/renode/usb_cdc_renode.c
    )
    message(STATUS "[minorCV] Backend: RENODE (macro TARGET_RENODE=1)")
elseif(TARGET_BACKEND_UPPER STREQUAL "STM32H7_HW")
    set(TARGET_MACRO "TARGET_STM32H7_HW=1")
    set(PORT_SOURCES
        ports/stm32h7/board_stm32h7.c
        ports/stm32h7/stm32_csi.c
        ports/stm32h7/hw_accel.c
        ports/stm32h7/lcd_st7735.c
        ports/stm32h7/storage_stm32h7.c
        ports/stm32h7/hw_io_stm32h7.c
        ports/stm32h7/usb_cdc_stm32h7.c
    )
    message(STATUS "[minorCV] Backend: STM32H7_HW (macro TARGET_STM32H7_HW=1)")
else()
    message(FATAL_ERROR
        "Unsupported TARGET_BACKEND='${TARGET_BACKEND}'. Use RENODE or STM32H7_HW.")
endif()

# ------------------------------------------------------------------------------
# Build mode: self-test suite (ON) vs clean application/REPL firmware (OFF)
# ------------------------------------------------------------------------------
option(ENABLE_SELF_TESTS "Run Step 0-5 self-test suites automatically on boot" ON)
if(ENABLE_SELF_TESTS)
    set(SELFTEST_MACRO "MINORCV_ENABLE_SELF_TESTS=1")
    set(SELFTEST_SOURCES
        src/test_memory.c
        src/test_imlib.c
        src/bench_imlib.c
    )
    message(STATUS "[minorCV] Self-Tests: ON (Step0-Step5 auto-verification enabled)")
else()
    set(SELFTEST_MACRO "MINORCV_ENABLE_SELF_TESTS=0")
    set(SELFTEST_SOURCES "")
    message(STATUS "[minorCV] Self-Tests: OFF (Clean MicroPython REPL application mode)")
endif()

# ------------------------------------------------------------------------------
# Cortex-M7 hard-float architecture flags
# ------------------------------------------------------------------------------
set(MCU_FLAGS
    -mcpu=cortex-m7
    -mthumb
    -mfpu=fpv5-d16
    -mfloat-abi=hard
)

# ------------------------------------------------------------------------------
# Minimal MicroPython Static Library (lib/micropython + mpy_port + modules)
# ------------------------------------------------------------------------------
set(MICROPY_DIR "${CMAKE_CURRENT_SOURCE_DIR}/lib/micropython")
include("${MICROPY_DIR}/py/py.cmake")

set(MPY_GENHDR_DIR "${CMAKE_CURRENT_BINARY_DIR}/genhdr")
set(MPY_GENHDR_OUTPUTS
    "${MPY_GENHDR_DIR}/mpversion.h"
    "${MPY_GENHDR_DIR}/qstrdefs.generated.h"
    "${MPY_GENHDR_DIR}/moduledefs.h"
    "${MPY_GENHDR_DIR}/root_pointers.h"
)

set(MPY_SHARED_SOURCES
    ${MICROPY_DIR}/shared/runtime/gchelper_native.c
    ${MICROPY_DIR}/shared/runtime/gchelper_thumb2.s
    ${MICROPY_DIR}/shared/runtime/pyexec.c
    ${MICROPY_DIR}/shared/runtime/stdout_helpers.c
    ${MICROPY_DIR}/shared/readline/readline.c
)

set(MPY_BINDING_SOURCES
    ${CMAKE_CURRENT_SOURCE_DIR}/mpy_port/mpy_runtime.c
    ${CMAKE_CURRENT_SOURCE_DIR}/modules/py_image.c
    ${CMAKE_CURRENT_SOURCE_DIR}/modules/py_csi.c
    ${CMAKE_CURRENT_SOURCE_DIR}/modules/py_proto.c
    ${CMAKE_CURRENT_SOURCE_DIR}/modules/py_lcd.c
    ${CMAKE_CURRENT_SOURCE_DIR}/modules/py_storage.c
    ${CMAKE_CURRENT_SOURCE_DIR}/modules/py_time.c
    ${CMAKE_CURRENT_SOURCE_DIR}/modules/py_machine.c
)

set(MPY_INCLUDE_DIRS
    ${CMAKE_CURRENT_SOURCE_DIR}/mpy_port
    ${CMAKE_CURRENT_SOURCE_DIR}/modules
    ${CMAKE_CURRENT_SOURCE_DIR}/common
    ${CMAKE_CURRENT_SOURCE_DIR}/lib/imlib
    ${CMAKE_CURRENT_SOURCE_DIR}/protocol
    ${CMAKE_CURRENT_BINARY_DIR}
    ${MICROPY_DIR}
)

set(MPY_QSTR_CFLAGS "")
foreach(_inc IN LISTS MPY_INCLUDE_DIRS)
    list(APPEND MPY_QSTR_CFLAGS "-I${_inc}")
endforeach()
list(APPEND MPY_QSTR_CFLAGS "-D${TARGET_MACRO}")

set(MPY_QSTR_SOURCES
    ${MICROPY_SOURCE_PY}
    ${MICROPY_DIR}/shared/runtime/pyexec.c
    ${MICROPY_DIR}/shared/runtime/stdout_helpers.c
    ${MICROPY_DIR}/shared/readline/readline.c
    ${MPY_BINDING_SOURCES}
)

add_custom_command(
    OUTPUT ${MPY_GENHDR_OUTPUTS}
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/cmake/mpy_genhdr.py
        --mpy-dir "${MICROPY_DIR}"
        --genhdr-dir "${MPY_GENHDR_DIR}"
        --cc "${CMAKE_C_COMPILER}"
        --port-qstr "${CMAKE_CURRENT_SOURCE_DIR}/mpy_port/qstrdefsport.h"
        --inc ${MPY_INCLUDE_DIRS}
        --defs "${TARGET_MACRO}"
        --sources ${MPY_QSTR_SOURCES}
    DEPENDS
        ${CMAKE_CURRENT_SOURCE_DIR}/cmake/mpy_genhdr.py
        ${CMAKE_CURRENT_SOURCE_DIR}/mpy_port/mpconfigport.h
        ${CMAKE_CURRENT_SOURCE_DIR}/mpy_port/mphalport.h
        ${CMAKE_CURRENT_SOURCE_DIR}/mpy_port/qstrdefsport.h
        ${MPY_BINDING_SOURCES}
    COMMENT "Generating MicroPython headers (mpversion, qstrdefs, moduledefs, root_pointers)"
    VERBATIM
)

add_custom_target(mpy_genhdr DEPENDS ${MPY_GENHDR_OUTPUTS})

add_library(micropython_core STATIC
    ${MICROPY_SOURCE_PY}
    ${MPY_SHARED_SOURCES}
    ${MPY_GENHDR_OUTPUTS}
)
add_dependencies(micropython_core mpy_genhdr)

target_include_directories(micropython_core PUBLIC
    ${MPY_INCLUDE_DIRS}
)

target_compile_definitions(micropython_core PRIVATE
    ${TARGET_MACRO}
)

target_compile_options(micropython_core PRIVATE
    ${MCU_FLAGS}
    $<$<COMPILE_LANGUAGE:C>:-std=gnu99>
    -Os
    -g
    -ffunction-sections
    -fdata-sections
    -fno-common
    $<$<COMPILE_LANGUAGE:C>:-Wall>
    $<$<COMPILE_LANGUAGE:C>:-Wno-unused-parameter>
)

# ------------------------------------------------------------------------------
# Firmware executable target
# ------------------------------------------------------------------------------
set(ELF_TARGET minorcv.elf)

add_executable(${ELF_TARGET}
    src/startup_stm32h743.s
    src/syscalls.c
    src/main.c
    ${SELFTEST_SOURCES}
    common/fb_alloc.c
    common/framebuffer.c
    lib/imlib/imlib_dtcm.c
    lib/imlib/blob.c
    lib/imlib/stats.c
    lib/imlib/filter.c
    lib/imlib/draw.c
    lib/imlib/features.c
    lib/imlib/pipeline.c
    lib/imlib/jpeg.c
    protocol/minorcv_proto.c
    ${MPY_BINDING_SOURCES}
    ${PORT_SOURCES}
)
add_dependencies(${ELF_TARGET} mpy_genhdr)

target_include_directories(${ELF_TARGET} PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/common
    ${CMAKE_CURRENT_SOURCE_DIR}/lib/imlib
    ${CMAKE_CURRENT_SOURCE_DIR}/protocol
    ${CMAKE_CURRENT_SOURCE_DIR}/mpy_port
    ${CMAKE_CURRENT_SOURCE_DIR}/modules
    ${CMAKE_CURRENT_BINARY_DIR}
)

target_include_directories(${ELF_TARGET} SYSTEM PRIVATE
    ${MICROPY_DIR}
)

target_compile_definitions(${ELF_TARGET} PRIVATE
    ${TARGET_MACRO}
    ${SELFTEST_MACRO}
)

target_compile_options(${ELF_TARGET} PRIVATE
    ${MCU_FLAGS}
    $<$<COMPILE_LANGUAGE:C>:-std=c11>
    $<$<COMPILE_LANGUAGE:C>:-Wall>
    $<$<COMPILE_LANGUAGE:C>:-Wextra>
    $<$<COMPILE_LANGUAGE:C>:-Wshadow>
    $<$<COMPILE_LANGUAGE:C>:-Wdouble-promotion>
    -ffunction-sections
    -fdata-sections
    -fno-common
    $<$<CONFIG:Debug>:-O0 -g3>
    $<$<CONFIG:Release>:-O2 -g -flto=auto>
    $<$<CONFIG:RelWithDebInfo>:-O2 -g3>
)

# Always optimize pure-C vision kernels aggressively (-O3 -funroll-loops) even in Debug builds
set_source_files_properties(
    lib/imlib/imlib_dtcm.c
    lib/imlib/blob.c
    lib/imlib/stats.c
    lib/imlib/filter.c
    lib/imlib/draw.c
    lib/imlib/features.c
    lib/imlib/pipeline.c
    lib/imlib/jpeg.c
    PROPERTIES COMPILE_OPTIONS "-O3;-funroll-loops"
)

set(LINKER_SCRIPT "${CMAKE_CURRENT_SOURCE_DIR}/stm32h743.ld")
set_target_properties(${ELF_TARGET} PROPERTIES
    LINK_DEPENDS "${LINKER_SCRIPT}"
)

target_link_options(${ELF_TARGET} PRIVATE
    ${MCU_FLAGS}
    $<$<CONFIG:Release>:-flto=auto>
    -T${LINKER_SCRIPT}
    --specs=nano.specs
    -Wl,--gc-sections
    -Wl,-Map=${CMAKE_CURRENT_BINARY_DIR}/minorcv.map
    -Wl,--print-memory-usage
)

target_link_libraries(${ELF_TARGET} PRIVATE
    micropython_core
    c
    m
    gcc
)

# ------------------------------------------------------------------------------
# Post-build: generate .bin / .hex and print section sizes
# ------------------------------------------------------------------------------
if(CMAKE_OBJCOPY)
    add_custom_command(TARGET ${ELF_TARGET} POST_BUILD
        COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:${ELF_TARGET}> ${CMAKE_CURRENT_BINARY_DIR}/minorcv.bin
        COMMAND ${CMAKE_OBJCOPY} -O ihex   $<TARGET_FILE:${ELF_TARGET}> ${CMAKE_CURRENT_BINARY_DIR}/minorcv.hex
        COMMENT "Generating minorcv.bin and minorcv.hex"
    )
endif()

if(CMAKE_SIZE)
    add_custom_command(TARGET ${ELF_TARGET} POST_BUILD
        COMMAND ${CMAKE_SIZE} --format=berkeley $<TARGET_FILE:${ELF_TARGET}>
        COMMENT "Firmware size summary:"
    )
endif()
