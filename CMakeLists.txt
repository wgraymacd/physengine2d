cmake_minimum_required(VERSION 3.24) # FIND_PACKAGE_ARGS needs 3.24 and up
project(Kinetic 
    VERSION 0.1.0 
    DESCRIPTION "2D/3D physics library" 
    LANGUAGES CXX
)

# ---- Options ---------------------------------------------------------------
# PROJECT_IS_TOP_LEVEL is true only when this repo is configured directly. When an app pulls us in via add_subdirectory/FetchContent it is false, so we don't install or export anything in that case.
option(KINETIC_BUILD_RENDER "Build the SDL3 debug-draw backend" ON)
option(KINETIC_INSTALL      "Generate install/export rules"     ${PROJECT_IS_TOP_LEVEL})
include(CTest)

if(PROJECT_IS_TOP_LEVEL)
  set(CMAKE_EXPORT_COMPILE_COMMANDS ON)  # lets VS Code (cpptools/clangd) find flags
endif()

# ---- Helper Modules --------------------------------------------------------
include(GNUInstallDirs) # built-in module that defines CMAKE_INSTALL_LIBDIR, CMAKE_INSTALL_INCLUDEDIR, etc. with the right per-platform names
include(CMakePackageConfigHelpers) # built-in module that provides configure_package_config_file and write_basic_package_version_file
include(cmake/KineticWarnings.cmake)

# ---- Modules ---------------------------------------------------------------
add_subdirectory(core)
add_subdirectory(physics2d) # depends on core so must come after

if(BUILD_TESTING)
  add_subdirectory(tests)
endif()

# 
set(KINETIC_HAS_RENDER OFF)
if(KINETIC_BUILD_RENDER)
    add_subdirectory(render) # sets KINETIC_RENDER_EXPORTABLE
    set(KINETIC_HAS_RENDER ${KINETIC_RENDER_EXPORTABLE})
endif()

# ---- Install / Export (so other projects can find_package(Kinetic)) --------
if (KINETIC_INSTALL)
    # build lists of which targets to install and which header folders to copy
    # leading '_' is convension for "local temp variable"
    set(_targets kinetic_core kinetic_physics2d)
    set(_include_dirs core/include/ physics2d/include/) # trailing '/' matters, "copy contents of this folder"
    if(KINETIC_HAS_RENDER)
        list(APPEND _targets kinetic_render)
        list(APPEND _include_dirs render/include/)
    elseif(KINETIC_BUILD_RENDER)
        # CMake can't export a target that depends on another which isn't also in an export set
        message(WARNING "Kinetic: SDL3 was fetched rather than found as a package, "
                        "so Kinetic::render will NOT be installed. Install SDL3 "
                        "(e.g. via vcpkg) and re-configure to export it.")
    endif()

    # copy built artifacts to install location
    install(TARGETS ${_targets}
        EXPORT KineticTargets # records each target's properties into a named export set
        ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR} # for static libs like .a and .lib
        LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR} # for shared libs
        RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR} # executables and Windows DLLs
    )

    # copy header folder
    foreach(_dir IN LISTS _include_dirs)
        install(DIRECTORY ${_dir} DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
    endforeach()
  
    # writes export set to a file, KineticTargets.cmake, in the standard spot where find_package looks
    # using Kinetic:: as the namespace so consumers have to write Kinetic::physics2d
    set(_cmake_dir ${CMAKE_INSTALL_LIBDIR}/cmake/Kinetic)
    install(EXPORT KineticTargets NAMESPACE Kinetic:: DESTINATION ${_cmake_dir})
  
    # these functions produce the other files find_package expects
    # KineticConfig.cmake is the entry point, generated from .in template, it's what runs when someone calls find_package(Kinetic), it declares the SDL3 dependency (if renderer included) then loads KineticTargets.cmake, the @KINETIC_HAS_RENDER@ in the template gets replaced with this file's actual value of that variable at configure time
    # KineticConfigureVersion.cmake lets consumers write find_package(Kinetic 0.1) and have CMake check compatibility, SameMajorVersion means any version with the same major number setisfies the request
    configure_package_config_file(cmake/KineticConfig.cmake.in
        ${CMAKE_CURRENT_BINARY_DIR}/KineticConfig.cmake
        INSTALL_DESTINATION ${_cmake_dir})
    write_basic_package_version_file(
        ${CMAKE_CURRENT_BINARY_DIR}/KineticConfigVersion.cmake
        COMPATIBILITY SameMajorVersion)

    # copies both generated files into the same folder as the targets file
    install(FILES
        ${CMAKE_CURRENT_BINARY_DIR}/KineticConfig.cmake
        ${CMAKE_CURRENT_BINARY_DIR}/KineticConfigVersion.cmake
        DESTINATION ${_cmake_dir})
endif()
