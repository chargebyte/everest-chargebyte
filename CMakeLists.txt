cmake_minimum_required(VERSION 3.14.7)

project(everest-chargebyte
    VERSION 0.35.0
    DESCRIPTION "chargebyte's Hardware EVerest Modules"
    LANGUAGES C CXX
)

find_package(everest-cmake 0.4 REQUIRED
    COMPONENTS bundling
    PATHS ../everest-cmake
)

set(CMAKE_CXX_STANDARD 17)

# search for package PkgConfig
find_package(PkgConfig REQUIRED)

# search for libgpiod
pkg_search_module(LIBGPIOD REQUIRED libgpiodcxx)

# options
option(CMAKE_RUN_CLANG_TIDY "Run clang-tidy" OFF)
option(everest-chargebyte_WITH_RA_UTILS "Enable ra-utils and safety controller support" OFF)
option(CBGPIOCHARGEPAUSE_BUILD_TESTING "Build CbGPIOChargePause tests" OFF)

# dependencies
if(NOT DISABLE_EDM)
    # FIXME (aw): this implicit definition for child projects is hacky
    set(THIRD_PARTY_APP_DST "${CMAKE_INSTALL_LIBEXECDIR}/everest/3rd_party")

    # everest::system is only provided if EVEREST_DEPENDENCY_ENABLED_SDBUS_CPP
    # is explicitly on, or if the module Linux_Systemd_Rauc is built
    set(EVEREST_DEPENDENCY_ENABLED_SDBUS_CPP ON)
    evc_setup_edm()
else()
    find_package(everest-core REQUIRED)
endif()

if(everest-chargebyte_WITH_RA_UTILS)
    find_package(ra-utils REQUIRED)
endif()

if(CBGPIOCHARGEPAUSE_BUILD_TESTING)
    enable_testing()
endif()

# Share the core API compatibility mode before creating this project's modules.
set(CHARGEBYTE_EVEREST_CORE_VERSION "")

if (DEFINED everest-core_VERSION AND NOT "${everest-core_VERSION}" STREQUAL "")
    set(CHARGEBYTE_EVEREST_CORE_VERSION "${everest-core_VERSION}")
elseif (DEFINED CPM_PACKAGE_everest-core_SOURCE_DIR)
    set(EVEREST_CORE_CMAKE_FILE "${CPM_PACKAGE_everest-core_SOURCE_DIR}/CMakeLists.txt")
    if (NOT EXISTS "${EVEREST_CORE_CMAKE_FILE}")
        message(FATAL_ERROR "Could not find the everest-core CMake project at ${EVEREST_CORE_CMAKE_FILE}")
    endif()

    file(READ "${EVEREST_CORE_CMAKE_FILE}" EVEREST_CORE_CMAKE_CONTENT)
    string(
        REGEX MATCH
        "project\\([ \t\r\n]*everest-core[ \t\r\n]+VERSION[ \t\r\n]+([0-9]+\\.[0-9]+\\.[0-9]+)"
        EVEREST_CORE_VERSION_MATCH
        "${EVEREST_CORE_CMAKE_CONTENT}"
    )
    if ("${EVEREST_CORE_VERSION_MATCH}" STREQUAL "")
        message(FATAL_ERROR "Could not parse the everest-core project VERSION from ${EVEREST_CORE_CMAKE_FILE}")
    endif()
    set(CHARGEBYTE_EVEREST_CORE_VERSION "${CMAKE_MATCH_1}")
endif()

if ("${CHARGEBYTE_EVEREST_CORE_VERSION}" STREQUAL "")
    message(FATAL_ERROR
        "Could not determine the everest-core version for this project's API compatibility. "
        "Expected everest-core_VERSION from the installed package or CPM_PACKAGE_everest-core_SOURCE_DIR."
    )
endif()

add_library(chargebyte_everest_core_compat INTERFACE)
if (CHARGEBYTE_EVEREST_CORE_VERSION VERSION_LESS "2026.10.0")
    target_compile_definitions(chargebyte_everest_core_compat INTERFACE CHARGEBYTE_EVEREST_CORE_LEGACY_API)
    message(STATUS "EVerest compatibility: ${CHARGEBYTE_EVEREST_CORE_VERSION} (legacy API)")
else()
    target_compile_definitions(chargebyte_everest_core_compat INTERFACE CHARGEBYTE_EVEREST_CORE_MODERN_API)
    message(STATUS "EVerest compatibility: ${CHARGEBYTE_EVEREST_CORE_VERSION} (modern API)")
endif()

# library with utils/helpers
add_subdirectory("lib")

# CP utils
add_subdirectory("utils")

# make custom interfaces and types visible
if(CHARGEBYTE_EVEREST_CORE_VERSION VERSION_LESS "2026.10.0")
    set(CHARGEBYTE_COMPAT_DIR "${PROJECT_SOURCE_DIR}/compat/2026.02")
    ev_add_project(
        EV_PROJECT_DIRECTORY "${CHARGEBYTE_COMPAT_DIR}"
        EV_PROJECT_NAME everest-chargebyte-compat
        SKIP_DOC_GENERATION
    )
    install(
        FILES "${CHARGEBYTE_COMPAT_DIR}/interfaces/temperature_sensor.yaml"
        DESTINATION "${CMAKE_INSTALL_DATADIR}/everest/interfaces"
    )
endif()

ev_add_project()

if(TARGET cb-utils AND TARGET generate_cpp_files)
    add_dependencies(cb-utils generate_cpp_files)
endif()

# config
# FIXME (aw): this should be optional
add_subdirectory(config)

# install config
install(
    FILES config/bsp-only.yaml
    DESTINATION ${CMAKE_INSTALL_DATADIR}/everest/config
    RENAME config.yaml
)

# configure clang-tidy if requested
if(CMAKE_RUN_CLANG_TIDY)
    message("Enabling clang-tidy")
    set(CMAKE_CXX_CLANG_TIDY clang-tidy)
endif()

option(BUILD_CB_TESTING "Run unit tests" OFF)
if(BUILD_CB_TESTING)
    add_subdirectory(tests)
endif()
