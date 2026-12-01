# Header-only for now: math types and the DebugDraw interface.
add_library(kinetic_core INTERFACE) # interface libs have no compiled output, they exist only to carry properties to whatever links to it, would need to change this if ever adding .cpp files to core, along with other interface things below

# add this alias to make in-tree build and installed package look the same to consumers
# we name the library kinetic_core cuz names are global across entire build
add_library(Kinetic::core ALIAS kinetic_core)
set_target_properties(kinetic_core PROPERTIES EXPORT_NAME core)

# $<...> are generator expressions, evaluated at build time, headers live in different places depending on the context (build from source tree or install)
target_include_directories(kinetic_core INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>)

# better than setting CMAKE_CXX_STANDARD globally, because it travels with the target and a consumer can’t accidentally end up with an older standard that breaks your headers
target_compile_features(kinetic_core INTERFACE cxx_std_20)
