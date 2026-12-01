add_library(kinetic_physics2d STATIC 
    src/World.cpp
    src/Geometry.cpp
    src/Narrowphase.cpp
    src/ContactSolver.cpp
)
add_library(Kinetic::physics2d ALIAS kinetic_physics2d)
set_target_properties(kinetic_physics2d PROPERTIES EXPORT_NAME physics2d)

target_include_directories(kinetic_physics2d 
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
    PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/src # private headers: stores, solver, narrowphase...
)
target_link_libraries(kinetic_physics2d PUBLIC Kinetic::core)  # note: NO SDL here, ever
target_compile_features(kinetic_physics2d PUBLIC cxx_std_20)
kinetic_set_warnings(kinetic_physics2d)
