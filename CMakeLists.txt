cmake_minimum_required(VERSION 3.22)
project(bridge LANGUAGES CXX)

set(TROBOT_BRIDGE_RX_CAPACITY 8 CACHE STRING "Maximum number of Bridge RX channels (0..65535)")
if(NOT TROBOT_BRIDGE_RX_CAPACITY MATCHES "^(0|[1-9][0-9]*)$" OR TROBOT_BRIDGE_RX_CAPACITY GREATER 65535)
    message(FATAL_ERROR "TROBOT_BRIDGE_RX_CAPACITY must be a decimal integer from 0 to 65535")
endif()

add_library(bridge STATIC src/bridge.cc src/wire.cc src/serial.cc src/usb.cc)
target_compile_features(bridge PUBLIC cxx_std_23)
target_compile_definitions(bridge PRIVATE TROBOT_BRIDGE_RX_CAPACITY=${TROBOT_BRIDGE_RX_CAPACITY})
target_compile_options(bridge PRIVATE $<$<CONFIG:Debug>:-O3>)
target_include_directories(bridge PUBLIC include PRIVATE internal)
target_link_libraries(bridge PUBLIC bsp PRIVATE components::utils)

add_library(components::bridge ALIAS bridge)
