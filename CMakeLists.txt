cmake_minimum_required(VERSION 3.10)
project(Kinematics_Robot_Delta_3DOF_Library_C
    VERSION 1.0.0
    DESCRIPTION "C99 forward and inverse kinematics library for 3-DOF Delta parallel robots"
    LANGUAGES C
)

if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
    set(KINEMATICS_IS_TOP_LEVEL ON)
else()
    set(KINEMATICS_IS_TOP_LEVEL OFF)
endif()

option(KINEMATICS_USE_DOUBLE "Use double precision instead of float" OFF)
option(KINEMATICS_BUILD_EXAMPLES "Build example executable" ${KINEMATICS_IS_TOP_LEVEL})
option(KINEMATICS_INSTALL "Generate install target" ${KINEMATICS_IS_TOP_LEVEL})

include(GNUInstallDirs)

# Cấu hình thư viện kinematics_delta
add_library(kinematics_delta
    src/kinematics_core.c
)
add_library(kinematics_delta::kinematics_delta ALIAS kinematics_delta)

target_compile_features(kinematics_delta PUBLIC c_std_99)
set_target_properties(kinematics_delta PROPERTIES
    C_EXTENSIONS OFF
    WINDOWS_EXPORT_ALL_SYMBOLS ON
    VERSION ${PROJECT_VERSION}
    SOVERSION ${PROJECT_VERSION_MAJOR}
)

# Thư mục include của thư viện
target_include_directories(kinematics_delta
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
    PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/src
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
    target_link_libraries(demo PRIVATE kinematics_delta::kinematics_delta)
endif()

# Cấu hình cài đặt (CMake install / find_package)
if(KINEMATICS_INSTALL)
    include(CMakePackageConfigHelpers)

    install(TARGETS kinematics_delta
        EXPORT kinematics_deltaTargets
        ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
        LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
        RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
    )

    install(DIRECTORY include/
        DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}
    )

    install(EXPORT kinematics_deltaTargets
        FILE kinematics_deltaTargets.cmake
        NAMESPACE kinematics_delta::
        DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/kinematics_delta
    )

    configure_package_config_file(
        ${CMAKE_CURRENT_SOURCE_DIR}/cmake/kinematics_deltaConfig.cmake.in
        ${CMAKE_CURRENT_BINARY_DIR}/kinematics_deltaConfig.cmake
        INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/kinematics_delta
    )

    write_basic_package_version_file(
        ${CMAKE_CURRENT_BINARY_DIR}/kinematics_deltaConfigVersion.cmake
        VERSION ${PROJECT_VERSION}
        COMPATIBILITY SameMajorVersion
    )

    install(FILES
        ${CMAKE_CURRENT_BINARY_DIR}/kinematics_deltaConfig.cmake
        ${CMAKE_CURRENT_BINARY_DIR}/kinematics_deltaConfigVersion.cmake
        DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/kinematics_delta
    )
endif()
