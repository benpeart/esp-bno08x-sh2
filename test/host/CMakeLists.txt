# Host tests: the component and CEVA's SH-2 library, built with the PC's own
# compiler against fake ESP-IDF/FreeRTOS and a simulated BNO08x.
#
#   cmake -S test/host -B build-host
#   cmake --build build-host
#   ctest --test-dir build-host --output-on-failure
#
# -DBNO08X_SANITIZE=ON adds AddressSanitizer and UndefinedBehaviorSanitizer
# (gcc/clang).
cmake_minimum_required(VERSION 3.16)
project(esp_bno08x_sh2_host_tests C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

option(BNO08X_SANITIZE "Build with AddressSanitizer and UndefinedBehaviorSanitizer" OFF)

get_filename_component(COMPONENT_DIR "${CMAKE_CURRENT_LIST_DIR}/../.." ABSOLUTE)

# Matches the default of CONFIG_BNO08X_SH2_OP_TIMEOUT_MS (Kconfig).
set(OP_TIMEOUT_MS 2000)

if(BNO08X_SANITIZE)
    if(MSVC)
        message(FATAL_ERROR "BNO08X_SANITIZE needs gcc or clang")
    endif()
    add_compile_options(-fsanitize=address,undefined -fno-sanitize-recover=all -fno-omit-frame-pointer)
    add_link_options(-fsanitize=address,undefined)
endif()

if(MSVC)
    add_compile_definitions(_CRT_SECURE_NO_WARNINGS)
endif()

# CEVA's library, as vendored and built by the component.
add_library(ceva_sh2 STATIC
    ${COMPONENT_DIR}/sh2/sh2.c
    ${COMPONENT_DIR}/sh2/shtp.c
    ${COMPONENT_DIR}/sh2/sh2_SensorValue.c
    ${COMPONENT_DIR}/sh2/sh2_util.c
    ${COMPONENT_DIR}/sh2/euler.c
)
target_include_directories(ceva_sh2 PUBLIC ${COMPONENT_DIR}/sh2)
target_compile_definitions(ceva_sh2 PRIVATE "SH2_DEFAULT_OP_TIMEOUT_US=(${OP_TIMEOUT_MS}*1000UL)")
if(UNIX)
    target_link_libraries(ceva_sh2 PUBLIC m)
endif()

# The component and the tests, with warnings as errors.
add_executable(test_bno08x
    test_bno08x.c
    fakes/fake_idf.c
    fakes/fake_hub.c
    ${COMPONENT_DIR}/src/bno08x_sh2.c
    ${COMPONENT_DIR}/src/bno08x_hal.c
)
target_include_directories(test_bno08x PRIVATE
    fakes/include
    fakes
    ${COMPONENT_DIR}/include
    ${COMPONENT_DIR}/src
)
target_compile_definitions(test_bno08x PRIVATE TEST_OP_TIMEOUT_MS=${OP_TIMEOUT_MS})
target_link_libraries(test_bno08x PRIVATE ceva_sh2)
if(MSVC)
    target_compile_options(test_bno08x PRIVATE /W4 /WX)
else()
    target_compile_options(test_bno08x PRIVATE -Wall -Wextra -Werror)
endif()

enable_testing()
add_test(NAME bno08x_sh2 COMMAND test_bno08x)
