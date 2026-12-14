cmake_minimum_required(VERSION 3.16)
project(CoreRelayStarter LANGUAGES C CXX)

option(RELAY_BUILD_WINDOW "Build the raylib starter window" ON)
set(RELAY_RAYLIB_SOURCE_DIR "" CACHE PATH "Optional path to an unpacked raylib source tree")

# Instructor-provided starter types and helpers
add_library(relay_support STATIC src/relay_support.cpp)
target_include_directories(relay_support PUBLIC include)
target_compile_features(relay_support PUBLIC cxx_std_17)

# Simulation engine library (independent of raylib)
add_library(relay_engine STATIC src/relay_sim.cpp)
target_include_directories(relay_engine PUBLIC include)
target_link_libraries(relay_engine PUBLIC relay_support)
target_compile_features(relay_engine PUBLIC cxx_std_17)

# Console runner for Tasks 1-6 verification and trace generation
add_executable(relay_console src/console_main.cpp)
target_link_libraries(relay_console PRIVATE relay_engine)
target_compile_features(relay_console PRIVATE cxx_std_17)

if(RELAY_BUILD_WINDOW)
    if(RELAY_RAYLIB_SOURCE_DIR)
        set(BUILD_EXAMPLES OFF CACHE BOOL "Build raylib examples" FORCE)
        add_subdirectory("${RELAY_RAYLIB_SOURCE_DIR}" "${CMAKE_BINARY_DIR}/raylib")
    else()
        find_package(raylib CONFIG REQUIRED)
    endif()
    add_executable(core_relay src/main.cpp)
    target_link_libraries(core_relay PRIVATE relay_engine raylib)
endif()
