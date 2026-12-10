cmake_minimum_required(VERSION 3.28)
# el71ovl: game overlay daemon for the el71-native runner (Xbox button -> overlay; rsvc 0x700, rsvc_proto.h =
# copy of runner/include/rsvc_proto.h).  Needs the siemens-mobile-hacks/sdk (https://github.com/siemens-mobile-hacks/sdk):
#   cmake -B build -S . -DSDK_PATH=/path/to/sdk && cmake --build build   ->  build/el71ovl_ELKA.elf
# Install: copy to 4:\ZBin\Daemons\ on the EL71 card (optional el71ovl.ini to 4:\ZBin\etc\).
set(SDK_PATH "$ENV{SIEMENS_SDK}" CACHE PATH "siemens-mobile-hacks/sdk checkout")
if(NOT SDK_PATH)
    set(SDK_PATH ${CMAKE_CURRENT_SOURCE_DIR}/../../../../sdk)
endif()
include(${SDK_PATH}/config.cmake)
project(el71ovl C)
add_executable(el71ovl_ELKA main.c)
target_compile_options(el71ovl_ELKA PRIVATE -O2 -Wall -std=gnu99)
target_link_libraries(el71ovl_ELKA PRIVATE crt crt_helper gcc c)
target_sdk_setup(el71ovl_ELKA ELKA)
