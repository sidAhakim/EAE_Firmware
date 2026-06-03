cmake_minimum_required(VERSION 3.20)
project(EAE_Firmware)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)


# MSVC = Microsoft Visual Studio compiler
if(MSVC)
    set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>") # Force MSVC to link the C/C++ runtime statically
    add_compile_options(/W4) # Very strict warnings
else()
    set(CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} -static")         # Force to link glibc and libstdc++ statically
    add_compile_options(-Wall -Wextra)
endif()

# Google TEST
# Loads CMake's package downloader and downloads 
include(FetchContent)
FetchContent_Declare(
    googletest
    URL https://github.com/google/googletest/archive/refs/tags/v1.14.0.zip
)


# Force GTest to build as a static library
set(BUILD_SHARED_LIBS OFF CACHE BOOL "" FORCE)

# Tell GTest to use static MSVC runtime /MT instead of /MD
set(gtest_force_shared_crt OFF CACHE BOOL "" FORCE)

FetchContent_MakeAvailable(googletest)

enable_testing()


include_directories(
    ${CMAKE_SOURCE_DIR}/src/CAN
    ${CMAKE_SOURCE_DIR}/src/PID
    ${CMAKE_SOURCE_DIR}/src/STATE_MACHINE
)

# Include all c codes. headers come with directory
add_library(library STATIC
    src/PID/pid.c
    src/CAN/can.c
    src/STATE_MACHINE/cooling_control.c
)


# Include directories into the builds
target_include_directories(library PUBLIC
    ${CMAKE_SOURCE_DIR}/src/CAN
    ${CMAKE_SOURCE_DIR}/src/PID
    ${CMAKE_SOURCE_DIR}/src/STATE_MACHINE
)

# Main Firmware Executable
add_executable(eae_firmware src/main.c)
target_link_libraries(eae_firmware PRIVATE library)

# GTest executable
add_executable(run_tests tests/test_all.cpp)
target_link_libraries(run_tests PRIVATE library GTest::gtest_main)

include(GoogleTest)                                                 # Enable GoogleTest integration utilities
gtest_discover_tests(run_tests)                                     # Run the test executable
