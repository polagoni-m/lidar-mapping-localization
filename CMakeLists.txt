cmake_minimum_required(VERSION 3.25)
project(lidar_mapping_localization VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

option(LML_BUILD_TESTS "Build unit tests" ON)
option(LML_BUILD_APPS "Build command line apps" ON)

find_package(Eigen3 3.3 REQUIRED NO_MODULE)
find_package(OpenMP REQUIRED)

# Sophus is header-only and not packaged for Ubuntu 24.04, so a pinned tag is fetched.
if(NOT TARGET Sophus::Sophus)
  include(FetchContent)
  set(BUILD_SOPHUS_TESTS OFF CACHE BOOL "" FORCE)
  set(BUILD_SOPHUS_EXAMPLES OFF CACHE BOOL "" FORCE)
  set(SOPHUS_USE_BASIC_LOGGING ON CACHE BOOL "" FORCE)
  FetchContent_Declare(sophus
    GIT_REPOSITORY https://github.com/strasdat/Sophus.git
    GIT_TAG 1.22.10
    GIT_SHALLOW TRUE
    SYSTEM)
  FetchContent_MakeAvailable(sophus)
endif()

set(LML_WARNINGS -Wall -Wextra -Wpedantic)

add_subdirectory(src)
if(LML_BUILD_APPS)
  add_subdirectory(apps)
endif()
if(LML_BUILD_TESTS)
  enable_testing()
  add_subdirectory(tests)
endif()
