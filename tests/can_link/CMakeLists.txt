cmake_minimum_required(VERSION 3.20.0)

# west build ... -- -DNODE=front   (or rear)
if(NOT NODE STREQUAL "front" AND NOT NODE STREQUAL "rear")
  message(FATAL_ERROR "Say which node this is for: -- -DNODE=front or -- -DNODE=rear")
endif()
set(DTC_OVERLAY_FILE ${CMAKE_CURRENT_SOURCE_DIR}/${NODE}.overlay)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(can_link_test)

if(NODE STREQUAL "front")
  target_compile_definitions(app PRIVATE NODE_FRONT)
endif()
target_sources(app PRIVATE src/main.c src/hal_stm32.c)
