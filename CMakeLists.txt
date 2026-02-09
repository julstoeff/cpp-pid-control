cmake_minimum_required(VERSION 3.10)

project(CppPidControl VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# --- 1. The Header-only Library (INTERFACE) ---
add_library(CppPidControl INTERFACE)

target_include_directories(CppPidControl INTERFACE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)

# Compiler warnings for the lib
if(MSVC)
    target_compile_options(CppPidControl INTERFACE /W4)
else()
    target_compile_options(CppPidControl INTERFACE -Wall -Wextra -Wpedantic)
endif()

# --- 2. Build Example---
option(BUILD_EXAMPLES "Build example application" ON)

if(BUILD_EXAMPLES)
    add_executable(CppPidControlDemo examples/demo_main.cpp)

    target_include_directories(CppPidControlDemo PRIVATE examples)

    target_link_libraries(CppPidControlDemo PRIVATE CppPidControl)
endif()

# --- 3. Testing ---
if(BUILD_TESTING)
    include(FetchContent)
    FetchContent_Declare(
      Catch2
      GIT_REPOSITORY https://github.com/catchorg/Catch2.git
      GIT_TAG v3.4.0
    )
    FetchContent_MakeAvailable(Catch2)

    add_executable(CppPidControlTests tests/test_tuner.cpp)
    
    target_link_libraries(CppPidControlTests PRIVATE CppPidControl Catch2::Catch2WithMain)
    
    include(CTest)
    add_test(NAME PID_Test COMMAND CppPidControlTests)
endif()