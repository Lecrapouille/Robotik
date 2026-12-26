# SPDX-License-Identifier: GPL-3.0-or-later OR LicenseRef-RobotIK-Commercial
# Copyright (c) 2020-2026 Quentin Quadrat
#
# This file is part of RobotIK. See LICENSING.md for details.
#
# The physics and kinematics of RobotIK, for the desktop and for the web page
# (Emscripten): MuJoCo, Pinocchio and what Pinocchio needs (Eigen, Boost,
# console_bridge, urdfdom). MyMakefile fetches the sources
# (external/external.mk, target physics) and gives their folders here; this
# project builds them in order and installs them, as static libraries, in
# one prefix: static libraries for the page (it links no shared library),
# shared ones on the desktop (MuJoCo and urdfdom make only shared ones
# there); on Windows, MuJoCo is a DLL and the others are static. On the desktop, 'make forge' takes them from conda-forge instead:
# faster, but not the versions locked here.
#
# Why a project of its own: each library finds the ones before it with
# find_package, so they must share a prefix, and MuJoCo has no install rules
# with Emscripten.

cmake_minimum_required(VERSION 3.16)
# C: to know the C compiler that MuJoCo will use (its linker choice below).
project(RobotIKPhysics LANGUAGES C)

include(ExternalProject)

# Jobs of the Pinocchio build: one per 3 GB of RAM, at most one per core.
cmake_host_system_information(RESULT ROBOTIK_MEM_MB QUERY TOTAL_PHYSICAL_MEMORY)
cmake_host_system_information(RESULT ROBOTIK_CORES QUERY NUMBER_OF_LOGICAL_CORES)
math(EXPR PINOCCHIO_JOBS "${ROBOTIK_MEM_MB} / 3072")
if(PINOCCHIO_JOBS LESS 1)
    set(PINOCCHIO_JOBS 1)
elseif(PINOCCHIO_JOBS GREATER ROBOTIK_CORES)
    set(PINOCCHIO_JOBS ${ROBOTIK_CORES})
endif()

foreach(source BOOST_SOURCE CONSOLE_BRIDGE_SOURCE URDFDOM_HEADERS_SOURCE
               URDFDOM_SOURCE PINOCCHIO_SOURCE MUJOCO_SOURCE EIGEN_SOURCE)
    if(NOT IS_DIRECTORY "${${source}}")
        message(FATAL_ERROR "${source} is not a folder: '${${source}}'")
    endif()
endforeach()

set(PREFIX "${CMAKE_INSTALL_PREFIX}")
set(PHYSICS_CXX_FLAGS "")
set(PHYSICS_SHARED ON)
set(PHYSICS_INCLUDE "")
set(MUJOCO_KIND "")
if(CMAKE_TOOLCHAIN_FILE MATCHES "Emscripten")
    # Emscripten has no threads in the page: Boost would then take its
    # Windows mutex. Its pthread stubs are enough.
    set(PHYSICS_CXX_FLAGS "-DBOOST_HAS_PTHREADS")
    set(PHYSICS_SHARED OFF)
    set(PHYSICS_INCLUDE -DCMAKE_PROJECT_INCLUDE=${CMAKE_CURRENT_SOURCE_DIR}/static-only.cmake)
    set(MUJOCO_KIND ${PHYSICS_INCLUDE})
elseif(MINGW)
    # MuJoCo builds with -Werror. GCC checks its printf formats with the
    # rules of the old Microsoft runtime, which has no %zu; the UCRT of MSYS2
    # prints it well.
    # Pinocchio takes every Windows compiler for the one of Microsoft. As a
    # DLL, GCC does not export the templates it instantiates: a static library
    # keeps them, and so must the libraries it uses. Its config.hpp forgets
    # two empty macros for a static library.
    set(PHYSICS_CXX_FLAGS "-Wno-error=format -Wno-error=format-extra-args -D__FUNCSIG__=__PRETTY_FUNCTION__ -D_USE_MATH_DEFINES -DPINOCCHIO_STATIC -DPINOCCHIO_PARSERS_STATIC -DPINOCCHIO_EXPLICIT_INSTANTIATION_DECLARATION_DLLAPI= -DPINOCCHIO_EXPLICIT_INSTANTIATION_DEFINITION_DLLAPI= -DURDFDOM_STATIC -DCONSOLE_BRIDGE_STATIC_DEFINE")
    set(PHYSICS_SHARED OFF)
    set(PHYSICS_INCLUDE -DCMAKE_PROJECT_INCLUDE=${CMAKE_CURRENT_SOURCE_DIR}/static-only.cmake)
    set(MUJOCO_KIND -DBUILD_SHARED_LIBS=ON)
endif()
set(COMMON_ARGS
    -DCMAKE_TOOLCHAIN_FILE=${CMAKE_TOOLCHAIN_FILE}
    -DCMAKE_CROSSCOMPILING_EMULATOR=${CMAKE_CROSSCOMPILING_EMULATOR}
    -DCMAKE_BUILD_TYPE=Release
    -DCMAKE_INSTALL_PREFIX=${PREFIX}
    -DCMAKE_INSTALL_LIBDIR=lib
    -DCMAKE_PREFIX_PATH=${PREFIX}
    -DCMAKE_FIND_ROOT_PATH=${PREFIX}
    -DCMAKE_POLICY_VERSION_MINIMUM=3.5
    -DBUILD_SHARED_LIBS=${PHYSICS_SHARED}
    # The static libraries of MuJoCo (tinyxml2...) go into shared ones.
    -DCMAKE_POSITION_INDEPENDENT_CODE=ON
    # The libraries find each other in the prefix once installed.
    -DCMAKE_INSTALL_RPATH=${PREFIX}/lib
    -DBUILD_TESTING=OFF
    "-DCMAKE_CXX_FLAGS=${PHYSICS_CXX_FLAGS}")

# MuJoCo links with lld when its C compiler accepts -fuse-ld=lld, and always
# with link-time optimization. lld cannot read the LTO objects of GCC: the
# library comes out empty (8 KiB, no mj_* symbol) and RobotIK does not link.
# With GCC, MuJoCo then takes gold or the default linker, which read them.
# MuJoCo gets the same C compiler, so the test and the build agree.
set(MUJOCO_LINKER "")
if(CMAKE_C_COMPILER_ID STREQUAL "GNU")
    set(MUJOCO_LINKER -DSUPPORTS_LLD=OFF -DSUPPORTS_LLD_LINK=OFF)
endif()
if(NOT CMAKE_TOOLCHAIN_FILE)
    list(APPEND MUJOCO_LINKER -DCMAKE_C_COMPILER=${CMAKE_C_COMPILER})
endif()

### MuJoCo: only the library and the static libraries it fetches. Its wasm
### bindings (TypeScript) are not built; install-mujoco.cmake copies it, as
### it has no install rules with Emscripten.
ExternalProject_Add(mujoco
    SOURCE_DIR ${MUJOCO_SOURCE}
    CMAKE_ARGS ${COMMON_ARGS}
        -DMUJOCO_BUILD_EXAMPLES=OFF -DMUJOCO_BUILD_SIMULATE=OFF
        -DMUJOCO_BUILD_TESTS=OFF -DMUJOCO_BUILD_TESTS_WASM=OFF
        -DMUJOCO_TEST_PYTHON_UTIL=OFF -DMUJOCO_WASM_THREADS=OFF
        ${MUJOCO_LINKER} ${MUJOCO_KIND}
    BUILD_COMMAND ${CMAKE_COMMAND} --build <BINARY_DIR> --target mujoco
    INSTALL_COMMAND ${CMAKE_COMMAND} -DSOURCE=<SOURCE_DIR> -DBINARY=<BINARY_DIR>
        -DPREFIX=${PREFIX} -P ${CMAKE_CURRENT_SOURCE_DIR}/install-mujoco.cmake)

### Eigen, headers and CMake package.
ExternalProject_Add(eigen
    SOURCE_DIR ${EIGEN_SOURCE}
    CMAKE_ARGS ${COMMON_ARGS} ${PHYSICS_INCLUDE} -DEIGEN_BUILD_DOC=OFF
    BUILD_COMMAND "")

### Boost: only filesystem and serialization are compiled (Pinocchio links
### them); the other libraries are headers, all copied in the prefix.
ExternalProject_Add(boost
    SOURCE_DIR ${BOOST_SOURCE}
    # | stands for ; in the list given to Boost (ExternalProject splits on ;).
    LIST_SEPARATOR |
    # On Windows, Boost writes the compiler in the names of its libraries,
    # and Pinocchio does not find them: the plain names everywhere.
    CMAKE_ARGS ${COMMON_ARGS} ${PHYSICS_INCLUDE} -DBOOST_INCLUDE_LIBRARIES=filesystem|serialization
        -DBOOST_INSTALL_LAYOUT=system
    INSTALL_COMMAND ${CMAKE_COMMAND} --install <BINARY_DIR>
    COMMAND ${CMAKE_COMMAND} -DSOURCE=<SOURCE_DIR> -DPREFIX=${PREFIX}
        -P ${CMAKE_CURRENT_SOURCE_DIR}/install-boost-headers.cmake)

ExternalProject_Add(console_bridge
    SOURCE_DIR ${CONSOLE_BRIDGE_SOURCE}
    CMAKE_ARGS ${COMMON_ARGS} ${PHYSICS_INCLUDE})

ExternalProject_Add(urdfdom_headers
    SOURCE_DIR ${URDFDOM_HEADERS_SOURCE}
    CMAKE_ARGS ${COMMON_ARGS} ${PHYSICS_INCLUDE}
    BUILD_COMMAND "")

### urdfdom reads XML with the tinyxml2 of MuJoCo (one copy in the page).
ExternalProject_Add(urdfdom
    SOURCE_DIR ${URDFDOM_SOURCE}
    CMAKE_ARGS ${COMMON_ARGS} ${PHYSICS_INCLUDE}
        -DTINYXML2_INCLUDE_DIR=${PREFIX}/include
        -DTINYXML2_LIBRARY=${PREFIX}/lib/libtinyxml2.a
    DEPENDS mujoco console_bridge urdfdom_headers)

### Pinocchio: the URDF parser and the algorithms, no Python, no collision.
ExternalProject_Add(pinocchio
    SOURCE_DIR ${PINOCCHIO_SOURCE}
    CMAKE_ARGS ${COMMON_ARGS}
        -DCMAKE_PROJECT_INCLUDE=${CMAKE_CURRENT_SOURCE_DIR}/pinocchio-prefix.cmake
        -DBUILD_PYTHON_INTERFACE=OFF -DBUILD_WITH_URDF_SUPPORT=ON
        -DBUILD_WITH_COLLISION_SUPPORT=OFF -DBUILD_EXAMPLES=OFF
        -DBUILD_BENCHMARK=OFF -DBUILD_UTILS=OFF -DPINOCCHIO_BUILD_VISUALIZERS=OFF
        -DINSTALL_DOCUMENTATION=OFF -DBUILD_DOCUMENTATION=OFF
    # One file of Pinocchio takes up to 3 GB to compile: one job per 3 GB
    # of RAM, else the machine swaps.
    BUILD_COMMAND ${CMAKE_COMMAND} --build <BINARY_DIR> -j ${PINOCCHIO_JOBS}
    DEPENDS eigen boost urdfdom)
