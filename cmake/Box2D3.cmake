include(FetchContent)

FetchContent_Declare(
    box2d3
    GIT_REPOSITORY https://github.com/erincatto/box2d.git
    GIT_TAG v3.2.0
    GIT_SHALLOW TRUE
    SOURCE_SUBDIR jade_b2d_no_add_subdirectory
)
FetchContent_MakeAvailable(box2d3)

function(jade_b2d_apply_deterministic_flags target)
    if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
        if(CMAKE_C_COMPILER_FRONTEND_VARIANT STREQUAL "MSVC")
            target_compile_options(${target} PRIVATE /clang:-ffp-contract=off)
        else()
            target_compile_options(${target} PRIVATE -ffp-contract=off)
        endif()
    endif()
endfunction()

find_package(Threads REQUIRED)

file(GLOB JADE_B2D_BOX2D3_SOURCES CONFIGURE_DEPENDS "${box2d3_SOURCE_DIR}/src/*.c")

add_library(jade_b2d_box2d3 STATIC ${JADE_B2D_BOX2D3_SOURCES} )

target_include_directories(jade_b2d_box2d3
    PUBLIC
        $<BUILD_INTERFACE:${box2d3_SOURCE_DIR}/include>
    PRIVATE
        ${box2d3_SOURCE_DIR}/src
)

set_target_properties(jade_b2d_box2d3 PROPERTIES
    C_STANDARD 17
    C_STANDARD_REQUIRED YES
    C_EXTENSIONS YES
    C_VISIBILITY_PRESET hidden
    POSITION_INDEPENDENT_CODE ON
)

target_link_libraries(jade_b2d_box2d3 PUBLIC Threads::Threads)
if(UNIX AND NOT APPLE AND NOT EMSCRIPTEN)
    target_link_libraries(jade_b2d_box2d3 PUBLIC m)
endif()

target_compile_definitions(jade_b2d_box2d3 PUBLIC "$<$<CONFIG:RELWITHDEBINFO>:B2_ENABLE_ASSERT>")

if(JADE_B2D_BOX2D_DISABLE_SIMD)
    target_compile_definitions(jade_b2d_box2d3 PRIVATE BOX2D_DISABLE_SIMD)
endif()

if(JADE_B2D_BOX2D_VALIDATE)
    target_compile_definitions(jade_b2d_box2d3 PRIVATE BOX2D_VALIDATE)
endif()

if(MSVC AND NOT CMAKE_C_COMPILER_ID STREQUAL "Clang" AND NOT JADE_B2D_BOX2D_DISABLE_SIMD
   AND CMAKE_C_COMPILER_ARCHITECTURE_ID MATCHES "^(x64|X86)$")
    set_source_files_properties(
        "${box2d3_SOURCE_DIR}/src/contact_solver_w8.c"
        PROPERTIES COMPILE_OPTIONS "/arch:AVX2"
    )
endif()

jade_b2d_apply_deterministic_flags(jade_b2d_box2d3)
