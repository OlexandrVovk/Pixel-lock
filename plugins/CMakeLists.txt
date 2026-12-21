cmake_minimum_required(VERSION 3.16)
project(fpvsim_plugins LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()

find_package(gz-sim8 REQUIRED)
find_package(gz-plugin2 REQUIRED COMPONENTS register)
find_package(gz-transport13 REQUIRED)

add_library(FpvQuadDynamics SHARED FpvQuadDynamics.cc)
target_compile_options(FpvQuadDynamics PRIVATE -Wall -Wextra)
target_link_libraries(FpvQuadDynamics PRIVATE
  gz-sim8::gz-sim8
  gz-plugin2::register
  gz-transport13::gz-transport13)

add_library(PathFollower SHARED PathFollower.cc)
target_compile_options(PathFollower PRIVATE -Wall -Wextra)
target_link_libraries(PathFollower PRIVATE
  gz-sim8::gz-sim8
  gz-plugin2::register)
