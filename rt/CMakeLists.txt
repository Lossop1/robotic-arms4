cmake_minimum_required(VERSION 3.16)
project(robot_rt CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_executable(rt_cpp src/main.cpp)
target_compile_options(rt_cpp PRIVATE -Wall -Wextra -O2)

# Linux 上额外链接 pthread（Winsock 构建不需要）
if(UNIX)
  target_link_libraries(rt_cpp PRIVATE pthread)
endif()
