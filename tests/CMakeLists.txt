include(FetchContent)

FetchContent_Declare(
    doctest
    GIT_REPOSITORY https://github.com/doctest/doctest.git
    GIT_TAG v2.5.3
    GIT_SHALLOW TRUE
    SOURCE_SUBDIR jade_b2d_no_add_subdirectory
)

FetchContent_Declare(
    box2d242
    GIT_REPOSITORY https://github.com/erincatto/box2d.git
    GIT_TAG v2.4.2
    GIT_SHALLOW TRUE
    SOURCE_SUBDIR jade_b2d_no_add_subdirectory
)

FetchContent_MakeAvailable(doctest box2d242)

add_library(jade_b2d_doctest INTERFACE)
target_include_directories(jade_b2d_doctest INTERFACE ${doctest_SOURCE_DIR})

add_library(jade_b2d_test_main OBJECT Main.cpp)
target_link_libraries(jade_b2d_test_main PRIVATE jade_b2d_doctest)
target_compile_features(jade_b2d_test_main PRIVATE cxx_std_23)

file(GLOB JADE_B2D_BOX2D242_SOURCES CONFIGURE_DEPENDS
    "${box2d242_SOURCE_DIR}/src/collision/*.cpp"
    "${box2d242_SOURCE_DIR}/src/common/*.cpp"
    "${box2d242_SOURCE_DIR}/src/dynamics/*.cpp"
    "${box2d242_SOURCE_DIR}/src/rope/*.cpp"
)

add_library(jade_b2d_box2d242 STATIC ${JADE_B2D_BOX2D242_SOURCES})
target_include_directories(jade_b2d_box2d242
    PUBLIC ${box2d242_SOURCE_DIR}/include
    PRIVATE ${box2d242_SOURCE_DIR}/src
)
set_target_properties(jade_b2d_box2d242 PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED YES)

add_executable(jade_b2d_tests_api
    Api/BodyTests.cpp
    Api/CallbackTests.cpp
    Api/DebugDrawTests.cpp
    Api/ChainTests.cpp
    Api/EventTests.cpp
    Api/ExtrasTests.cpp
    Api/FunctionRefTests.cpp
    Api/IdTests.cpp
    Api/IsolationTests.cpp
    Api/JointTests.cpp
    Api/MathTests.cpp
    Api/MoverTests.cpp
    Api/QueryTests.cpp
    Api/ShapeTests.cpp
    Api/TaskSystemTests.cpp
    Api/ThreadTests.cpp
    Api/WorldTests.cpp
    $<TARGET_OBJECTS:jade_b2d_test_main>
)
target_link_libraries(jade_b2d_tests_api PRIVATE jade_b2d jade_b2d_doctest Threads::Threads)

add_executable(jade_b2d_tests_raw
    Raw/DefaultsTests.cpp
    Raw/EventQueryParityTests.cpp
    Raw/ExtrasParityTests.cpp
    Raw/JointMoverParityTests.cpp
    Raw/ParityTests.cpp
    $<TARGET_OBJECTS:jade_b2d_test_main>
)
target_link_libraries(jade_b2d_tests_raw PRIVATE jade_b2d jade_b2d_box2d3 jade_b2d_doctest)
target_include_directories(jade_b2d_tests_raw PRIVATE ${PROJECT_SOURCE_DIR}/src)

add_executable(jade_b2d_coexist Coexist/CoexistMain.cpp)
target_link_libraries(jade_b2d_coexist PRIVATE jade_b2d jade_b2d_box2d242)

foreach(target jade_b2d_tests_api jade_b2d_tests_raw jade_b2d_coexist)
    jade_b2d_apply_deterministic_flags(${target})
endforeach()

add_test(NAME jade_b2d_tests_api COMMAND jade_b2d_tests_api)
add_test(NAME jade_b2d_tests_raw COMMAND jade_b2d_tests_raw)
add_test(NAME jade_b2d_coexist COMMAND jade_b2d_coexist)
