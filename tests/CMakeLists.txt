# Dependency-free test runner (swap for Catch2/doctest whenever you like).
add_executable(physics2d_tests physics2d_tests.cpp)
target_link_libraries(physics2d_tests PRIVATE Kinetic::physics2d)
# Narrowphase tests call internal functions directly, so they see private headers.
target_include_directories(physics2d_tests PRIVATE ${PROJECT_SOURCE_DIR}/physics2d/src)
kinetic_set_warnings(physics2d_tests)
add_test(NAME physics2d COMMAND physics2d_tests)
