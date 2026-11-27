cmake_minimum_required(VERSION 3.25)

project(JadeBox2D
    VERSION 0.1.0
    DESCRIPTION "C++23 wrapper for Box2D 3.2"
    LANGUAGES C CXX
)

option(JADE_B2D_BUILD_TESTS "Build the jade_b2d tests" ${PROJECT_IS_TOP_LEVEL})
option(JADE_B2D_BUILD_EXAMPLES "Build the jade_b2d examples" ${PROJECT_IS_TOP_LEVEL})
option(JADE_B2D_INSTALL "Generate install rules" ${PROJECT_IS_TOP_LEVEL})
option(JADE_B2D_WARNINGS_AS_ERRORS "Treat jade_b2d warnings as errors" OFF)
option(JADE_B2D_BOX2D_DISABLE_SIMD "Disable Box2D SIMD math" OFF)
option(JADE_B2D_BOX2D_VALIDATE "Enable Box2D heavy validation (only effective without NDEBUG)" ON)

list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake")

include(Box2D3)

add_library(jade_b2d STATIC
    src/Body.cpp
    src/BodyExtras.cpp
    src/Chain.cpp
    src/Contact.cpp
    src/DebugDraw.cpp
    src/Defs.cpp
    src/Explosion.cpp
    src/Geometry.cpp
    src/Global.cpp
    src/Joint.cpp
    src/JointDef.cpp
    src/JointTypes.cpp
    src/Math.cpp
    src/Mover.cpp
    src/Query.cpp
    src/Rot.cpp
    src/Shape.cpp
    src/ShapeExtras.cpp
    src/World.cpp
    src/WorldEvents.cpp
    src/WorldJoints.cpp
    src/WorldQueries.cpp
    src/WorldTuning.cpp
)

add_library(jade_b2d::jade_b2d ALIAS jade_b2d)

target_compile_features(jade_b2d PUBLIC cxx_std_23)

target_include_directories(jade_b2d
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
    PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/src
)

target_link_libraries(jade_b2d PRIVATE jade_b2d_box2d3)

if(MSVC)
    target_compile_options(jade_b2d PRIVATE /W4 /permissive- /Zc:__cplusplus)
    if(JADE_B2D_WARNINGS_AS_ERRORS)
        target_compile_options(jade_b2d PRIVATE /WX)
    endif()
else()
    target_compile_options(jade_b2d PRIVATE -Wall -Wextra -Wpedantic)
    if(JADE_B2D_WARNINGS_AS_ERRORS)
        target_compile_options(jade_b2d PRIVATE -Werror)
    endif()
endif()

jade_b2d_apply_deterministic_flags(jade_b2d)

if(JADE_B2D_BUILD_TESTS)
    enable_testing()
    add_subdirectory(tests)
endif()

if(JADE_B2D_BUILD_EXAMPLES)
    add_subdirectory(examples)
endif()

if(JADE_B2D_INSTALL)
    include(GNUInstallDirs)
    include(CMakePackageConfigHelpers)

    install(TARGETS jade_b2d jade_b2d_box2d3
        EXPORT JadeBox2DTargets
        ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
        INCLUDES DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}
    )
    
    install(DIRECTORY include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
    install(EXPORT JadeBox2DTargets
        NAMESPACE jade_b2d::
        DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/JadeBox2D
    )

    configure_package_config_file(
        cmake/JadeBox2DConfig.cmake.in
        ${CMAKE_CURRENT_BINARY_DIR}/JadeBox2DConfig.cmake
        INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/JadeBox2D
    )

    write_basic_package_version_file(
        ${CMAKE_CURRENT_BINARY_DIR}/JadeBox2DConfigVersion.cmake
        VERSION ${PROJECT_VERSION}
        COMPATIBILITY SameMinorVersion
    )
    install(FILES
        ${CMAKE_CURRENT_BINARY_DIR}/JadeBox2DConfig.cmake
        ${CMAKE_CURRENT_BINARY_DIR}/JadeBox2DConfigVersion.cmake
        DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/JadeBox2D
    )
endif()
