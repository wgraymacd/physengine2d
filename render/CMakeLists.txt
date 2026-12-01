# SDL3 resolution order:
#   1. A target already provided by the parent project (SDL3::SDL3)
#   2. An installed package (vcpkg, system, CMAKE_PREFIX_PATH)
#   3. Download and build it with FetchContent
if(NOT TARGET SDL3::SDL3) # if a parent project already provided SDL3, don't touch it
  find_package(SDL3 3.2 CONFIG QUIET) # CONFIG means use SDL's own CMake package files, no guessing
  if(NOT SDL3_FOUND)
    message(STATUS "Kinetic: SDL3 not found, fetching it")
    include(FetchContent)
    set(SDL_SHARED OFF CACHE BOOL "" FORCE)        # static: no SDL3.dll to ship
    set(SDL_STATIC ON  CACHE BOOL "" FORCE)
    set(SDL_TESTS  OFF CACHE BOOL "" FORCE)
    set(SDL_TEST_LIBRARY OFF CACHE BOOL "" FORCE)
    FetchContent_Declare(SDL3
      GIT_REPOSITORY https://github.com/libsdl-org/SDL.git
      GIT_TAG        release-3.4.20
      GIT_SHALLOW    TRUE) # skips downloading full history
    FetchContent_MakeAvailable(SDL3)
  endif()
endif()

# Tell the root whether render can be exported (only if SDL3 is a real package).
set(KINETIC_RENDER_EXPORTABLE ${SDL3_FOUND} PARENT_SCOPE)

add_library(kinetic_render STATIC src/SdlDebugDraw.cpp)
add_library(Kinetic::render ALIAS kinetic_render)
set_target_properties(kinetic_render PROPERTIES EXPORT_NAME render)

target_include_directories(kinetic_render PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>)
target_link_libraries(kinetic_render PUBLIC Kinetic::core SDL3::SDL3)
target_compile_features(kinetic_render PUBLIC cxx_std_20)
kinetic_set_warnings(kinetic_render)
