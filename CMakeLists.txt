cmake_minimum_required(VERSION 3.10)
project(Kinematics_Robot_Delta_3DOF_Library_C C)

# Chỉ định chuẩn C
set(CMAKE_C_STANDARD 99)
set(CMAKE_C_STANDARD_REQUIRED ON)

option(KINEMATICS_USE_DOUBLE "Use double precision instead of float" OFF)
option(KINEMATICS_BUILD_EXAMPLES "Build example executable" ON)
option(KINEMATICS_BUILD_TESTS "Build unit tests" ON)

# Cấu hình thư viện kinematics_delta
add_library(kinematics_delta
    src/kinematics_core.c
)

# Thư mục include của thư viện
target_include_directories(kinematics_delta PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_include_directories(kinematics_delta PRIVATE
    src
)

if(KINEMATICS_USE_DOUBLE)
    target_compile_definitions(kinematics_delta PUBLIC KINEMATICS_USE_DOUBLE)
endif()

# Liên kết với thư viện toán học libm (bắt buộc đối với GCC/Linux)
if(UNIX AND NOT APPLE)
    target_link_libraries(kinematics_delta PUBLIC m)
endif()

# Cấu hình xây dựng dự án ví dụ (demo)
if(KINEMATICS_BUILD_EXAMPLES)
    add_executable(demo examples/main.c)
    target_link_libraries(demo PRIVATE kinematics_delta)
endif()

# Cấu hình unit test
if(KINEMATICS_BUILD_TESTS)
    enable_testing()
    add_executable(test_kinematics tests/test_kinematics.c)
    target_link_libraries(test_kinematics PRIVATE kinematics_delta)
    add_test(NAME test_kinematics COMMAND test_kinematics)
endif()
