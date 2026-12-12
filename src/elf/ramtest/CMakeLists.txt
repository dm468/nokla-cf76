cmake_minimum_required(VERSION 3.28)
# ramtest: how much RAM can an elf get? 1 MB blocks from the firmware malloc (swi 0x14) until NULL, pattern
# write + read back, re-verify all, free; grid on screen, log in 4:\ramtest.log (else 0:\ramtest.log).
# Needs the siemens-mobile-hacks/sdk (https://github.com/siemens-mobile-hacks/sdk):
#   cmake -B build -S . -DSDK_PATH=/path/to/sdk && cmake --build build   ->  build/ramtest_ELKA.elf
set(SDK_PATH "$ENV{SIEMENS_SDK}" CACHE PATH "siemens-mobile-hacks/sdk checkout")
if(NOT SDK_PATH)
    set(SDK_PATH ${CMAKE_CURRENT_SOURCE_DIR}/../../../../sdk)
endif()
include(${SDK_PATH}/config.cmake)
project(ramtest C)
add_executable(ramtest_ELKA src/main.c)
target_include_directories(ramtest_ELKA PRIVATE src)
target_compile_definitions(ramtest_ELKA PRIVATE __NO_LIBC)
target_compile_options(ramtest_ELKA PRIVATE -O2 -Wall -std=gnu99)
target_link_libraries(ramtest_ELKA PRIVATE crt crt_helper gcc)
target_sdk_setup(ramtest_ELKA ELKA)
set_target_properties(ramtest_ELKA PROPERTIES OUTPUT_NAME "ramtest_ELKA")
