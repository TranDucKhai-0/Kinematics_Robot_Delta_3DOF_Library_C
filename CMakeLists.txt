cmake_minimum_required(VERSION 3.10)
project(Kinematics_Robot_Delta_3DOF_Library_C C)

# Chỉ định chuẩn C
set(CMAKE_C_STANDARD 99)
set(CMAKE_C_STANDARD_REQUIRED ON)

# Cấu hình thư viện kinematics_delta
add_library(kinematics_delta 
    src/kinematics_core.c 
    src/kinematics_interface.c
)

# Thư mục include của thư viện
target_include_directories(kinematics_delta PUBLIC 
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_include_directories(kinematics_delta PRIVATE 
    src/include
)

# Liên kết với thư viện toán học libm (bắt buộc đối với GCC/Linux)
if(UNIX AND NOT APPLE)
    target_link_libraries(kinematics_delta PUBLIC m)
endif()

# Cấu hình xây dựng dự án ví dụ (demo)
add_executable(demo examples/demo.c)
target_link_libraries(demo PRIVATE kinematics_delta)
