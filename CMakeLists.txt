cmake_minimum_required(VERSION 3.20)
project(cpp_projects VERSION 1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

option(CPP_PROJECTS_BUILD_TESTS "Build unit tests" ON)
option(CPP_PROJECTS_SANITIZE "Build with AddressSanitizer and UBSan" OFF)
option(CPP_PROJECTS_TSAN "Build with ThreadSanitizer" OFF)

include(cmake/CompilerWarnings.cmake)

if(CPP_PROJECTS_SANITIZE)
  add_compile_options(-fsanitize=address,undefined -fno-omit-frame-pointer)
  add_link_options(-fsanitize=address,undefined)
endif()
if(CPP_PROJECTS_TSAN)
  add_compile_options(-fsanitize=thread)
  add_link_options(-fsanitize=thread)
endif()

find_package(Threads REQUIRED)

if(CPP_PROJECTS_BUILD_TESTS)
  enable_testing()
  include(FetchContent)
  FetchContent_Declare(
    googletest
    GIT_REPOSITORY https://github.com/google/googletest.git
    GIT_TAG v1.14.0
    GIT_SHALLOW TRUE)
  set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
  set(INSTALL_GTEST OFF CACHE BOOL "" FORCE)
  FetchContent_MakeAvailable(googletest)
  include(GoogleTest)
endif()

add_subdirectory(containers)
add_subdirectory(thread-pool)
add_subdirectory(route-planner)
add_subdirectory(sensor-fusion)
