cmake_minimum_required(VERSION 3.28)
# SD Bench (sdbench): memory card (4:\) / phone memory (0:\) speed test for the EL71 sw45 (a tool ELF, not needed by
# el71-native).  Needs the siemens-mobile-hacks/sdk (https://github.com/siemens-mobile-hacks/sdk):
#   cmake -B build -S . -DSDK_PATH=/path/to/sdk && cmake --build build   ->  build/sdbench_ELKA.elf
# Run: copy to the EL71 (e.g. 4:\ZBin\sdbench_ELKA.elf) and start it from the file manager; results also go to
# 4:\ZBin\sdbench.txt / 0:\Misc\sdbench.txt.  SDB_BUILD_TAG: the version shown on its screen (phone/elf: D10).
set(SDK_PATH "$ENV{SIEMENS_SDK}" CACHE PATH "siemens-mobile-hacks/sdk checkout")
if(NOT SDK_PATH)
    set(SDK_PATH ${CMAKE_CURRENT_SOURCE_DIR}/../../../../sdk)
endif()
include(${SDK_PATH}/config.cmake)
project(sdbench C)

set(SDB_BUILD_TAG "D10" CACHE STRING "build tag shown on the screen")
file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/build_id.h" "#define SDB_BUILD_TAG \"${SDB_BUILD_TAG}\"\n")

add_executable(sdbench_ELKA src/main.c)
target_include_directories(sdbench_ELKA PRIVATE src "${CMAKE_CURRENT_BINARY_DIR}")
target_compile_definitions(sdbench_ELKA PRIVATE __NO_LIBC)
target_compile_options(sdbench_ELKA BEFORE PUBLIC -std=gnu11 -Wall)
target_link_libraries(sdbench_ELKA PRIVATE crt crt_helper gcc)
target_sdk_setup(sdbench_ELKA ELKA)
set_target_properties(sdbench_ELKA PROPERTIES OUTPUT_NAME "sdbench_ELKA")
