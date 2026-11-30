cmake_minimum_required(VERSION 3.10)
# A Sparse Region-Based 3D Object Tracking Approach for the Real World
# =============================================================================
project(SRT3D)

# find_package() otherwise ignores <PackageName>_ROOT (CMP0074, CMake 3.12+).
if(POLICY CMP0074)
    cmake_policy(SET CMP0074 NEW)
endif()
# target_link_libraries() on srt3d from this directory; the target is created
# in src/ (CMP0079, CMake 3.13+).
if(POLICY CMP0079)
    cmake_policy(SET CMP0079 NEW)
endif()

# Options
# =============================================================================
option(USE_REALSENSE "Use an Intel RealSense D435 series camera" OFF)
# Libraries
# =============================================================================
if (WIN32)
    set(GLEW_STATIC true)
    set(OpenCV_STATIC true)
    set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>")
endif()
   
find_package(Eigen3 3.3.2 REQUIRED)
find_package(OpenGL REQUIRED)
# FindGLEW.cmake checks GLEW_INCLUDE_DIRS and GLEW_LIBRARIES inside
# find_package(), and overwrites those two variables from the search results.
# Seed the inputs it actually reads so the REQUIRED check can succeed.
set(GLEW_ROOT "E:/3rdParty/glew")
if(CMAKE_SIZEOF_VOID_P EQUAL 4)
    set(_GLEW_ARCH "Win32")
else()
    set(_GLEW_ARCH "x64")
endif()
set(_GLEW_LIB_DIR "${GLEW_ROOT}/lib/Release/${_GLEW_ARCH}")
foreach(_glew_var IN ITEMS
        GLEW_INCLUDE_DIR
        GLEW_LIBRARY
        GLEW_SHARED_LIBRARY
        GLEW_STATIC_LIBRARY
        GLEW_SHARED_LIBRARY_RELEASE
        GLEW_SHARED_LIBRARY_DEBUG
        GLEW_STATIC_LIBRARY_RELEASE
        GLEW_STATIC_LIBRARY_DEBUG)
    unset(${_glew_var} CACHE)
endforeach()
set(GLEW_INCLUDE_DIR "${GLEW_ROOT}/include" CACHE PATH "GLEW include directory" FORCE)
set(GLEW_SHARED_LIBRARY_RELEASE "${_GLEW_LIB_DIR}/glew32.lib" CACHE FILEPATH "GLEW shared library" FORCE)
set(GLEW_SHARED_LIBRARY_DEBUG "${_GLEW_LIB_DIR}/glew32.lib" CACHE FILEPATH "GLEW shared library" FORCE)
set(GLEW_STATIC_LIBRARY_RELEASE "${_GLEW_LIB_DIR}/glew32s.lib" CACHE FILEPATH "GLEW static library" FORCE)
set(GLEW_STATIC_LIBRARY_DEBUG "${_GLEW_LIB_DIR}/glew32s.lib" CACHE FILEPATH "GLEW static library" FORCE)
if(GLEW_STATIC AND NOT DEFINED GLEW_USE_STATIC_LIBS)
    set(GLEW_USE_STATIC_LIBS TRUE)
endif()
find_package(GLEW REQUIRED)
set(GLEW_INCLUDE_DIRS "${GLEW_ROOT}/include")
if(NOT GLEW_USE_STATIC_LIBS)
    set(GLEW_LIBRARIES "${_GLEW_LIB_DIR}/glew32.lib")
else()
    set(GLEW_LIBRARIES "${_GLEW_LIB_DIR}/glew32s.lib")
endif()
# Official GLFW Windows binaries do not ship glfw3Config.cmake.
# lib/glfw3.lib is built with /MD and references __imp_fmaxf / __imp_strncpy.
# This project links with /MT, so use the static UCRT build instead.
set(GLFW_ROOT "E:/3rdParty/glfw-3.5.1/glfw-3.5.1")
set(GLFW_INCLUDE_DIR "${GLFW_ROOT}/include")
set(GLFW_LIBRARY "${GLFW_ROOT}/lib-static-ucrt/glfw3.lib")
if(NOT EXISTS "${GLFW_INCLUDE_DIR}/GLFW/glfw3.h")
    message(FATAL_ERROR "GLFW header not found: ${GLFW_INCLUDE_DIR}/GLFW/glfw3.h")
endif()
if(NOT EXISTS "${GLFW_LIBRARY}")
    message(FATAL_ERROR "GLFW library not found: ${GLFW_LIBRARY}")
endif()
if(NOT TARGET glfw)
    add_library(glfw UNKNOWN IMPORTED)
    set_target_properties(glfw PROPERTIES
        IMPORTED_LOCATION "${GLFW_LIBRARY}"
        INTERFACE_INCLUDE_DIRECTORIES "${GLFW_INCLUDE_DIR}")
    if(WIN32)
        set_property(TARGET glfw APPEND PROPERTY INTERFACE_LINK_LIBRARIES gdi32 user32 shell32)
    endif()
endif()
set(glfw3_FOUND TRUE)
set(GLFW_FOUND TRUE)
set(GLFW_LIBRARIES "${GLFW_LIBRARY}")
message(STATUS "Using GLFW include: ${GLFW_INCLUDE_DIR}")
message(STATUS "Using GLFW library: ${GLFW_LIBRARY}")
find_package(OpenCV 4.12.0 REQUIRED)
if(USE_REALSENSE)
    # The SDK is not always installed where find_package looks. Accept a CMake
    # config when one exists, and otherwise import include/ + realsense2.lib.
    set(_realsense_roots
        "E:/3rdParty/realsense"
        "E:/3rdParty/librealsense"
        "E:/3rdParty/librealsense2"
        "E:/3rdParty/Intel RealSense SDK 2.0"
        "C:/Program Files (x86)/Intel RealSense SDK 2.0"
        "C:/Program Files/Intel RealSense SDK 2.0")
    set(_realsense_found FALSE)
    foreach(_root IN LISTS _realsense_roots)
        if(EXISTS "${_root}/lib/cmake/realsense2/realsense2Config.cmake")
            set(realsense2_DIR "${_root}/lib/cmake/realsense2" CACHE PATH "realsense2 config directory" FORCE)
            find_package(realsense2 REQUIRED CONFIG)
            set(_realsense_found TRUE)
            break()
        elseif(EXISTS "${_root}/share/realsense2/realsense2Config.cmake")
            set(realsense2_DIR "${_root}/share/realsense2" CACHE PATH "realsense2 config directory" FORCE)
            find_package(realsense2 REQUIRED CONFIG)
            set(_realsense_found TRUE)
            break()
        elseif(EXISTS "${_root}/include/librealsense2/rs.hpp")
            set(_realsense_lib "")
            foreach(_lib IN ITEMS
                    "${_root}/lib/x64/realsense2.lib"
                    "${_root}/lib/realsense2.lib"
                    "${_root}/lib/x64/Release/realsense2.lib"
                    "${_root}/lib/Release/realsense2.lib")
                if(EXISTS "${_lib}")
                    set(_realsense_lib "${_lib}")
                    break()
                endif()
            endforeach()
            if(_realsense_lib AND NOT TARGET realsense2::realsense2)
                add_library(realsense2::realsense2 UNKNOWN IMPORTED)
                set_target_properties(realsense2::realsense2 PROPERTIES
                    IMPORTED_LOCATION "${_realsense_lib}"
                    INTERFACE_INCLUDE_DIRECTORIES "${_root}/include")
                set(_realsense_found TRUE)
                message(STATUS "Using RealSense include: ${_root}/include")
                message(STATUS "Using RealSense library: ${_realsense_lib}")
                break()
            endif()
        endif()
    endforeach()
    if(NOT _realsense_found)
        message(FATAL_ERROR
            "realsense2 was not found. Install the Intel RealSense SDK 2.0, or place it at E:/3rdParty/realsense with include/librealsense2/rs.hpp and lib/x64/realsense2.lib.")
    endif()
endif()
find_package(OpenMP)
if(OPENMP_FOUND)
    set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} ${OpenMP_C_FLAGS}")
    set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${OpenMP_CXX_FLAGS}")
    set(CMAKE_EXE_LINKER_FLAGS "${CMAKE_EXE_LINKER_FLAGS} ${OpenMP_EXE_LINKER_FLAGS}")
endif()
# Compiler Settings
# =============================================================================
# Default settings
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_VISIBILITY_PRESET hidden)
include(CheckCXXCompilerFlag)
check_cxx_compiler_flag(-march HAS_MARCH)
check_cxx_compiler_flag(-mtune HAS_MTUNE)
if(HAS_MARCH)
    set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -march=native")
endif()
if(HAS_MTUNE)
    set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -mtune=native")
endif()
# Debug settings
check_cxx_compiler_flag(-ggdb HAS_GGDB)
check_cxx_compiler_flag(-Z7 HAS_Z7)
check_cxx_compiler_flag(-ftrapv HAS_FTRAPV)
check_cxx_compiler_flag(-Od HAS_OD)
if(HAS_GGDB)
    set(CMAKE_CXX_FLAGS_DEBUG "${CMAKE_CXX_FLAGS_DEBUG} -ggdb")
elseif(HAS_Z7)
    set(CMAKE_CXX_FLAGS_DEBUG "${CMAKE_CXX_FLAGS_DEBUG} -Z7")
endif()
if(HAS_FTRAPV)
    set(CMAKE_CXX_FLAGS_DEBUG "${CMAKE_CXX_FLAGS_DEBUG} -ftrapv")
endif()
if(HAS_OD)
    set(CMAKE_CXX_FLAGS_DEBUG "${CMAKE_CXX_FLAGS_DEBUG} -Od")
endif()
set(CMAKE_CXX_FLAGS_DEBUG "${CMAKE_CXX_FLAGS_DEBUG} -Wall")
# Release settings
check_cxx_compiler_flag(-Ob3 HAS_OB3)
check_cxx_compiler_flag(-O3 HAS_O3)
check_cxx_compiler_flag(-Ob2 HAS_OB2)
check_cxx_compiler_flag(-O2 HAS_O2)
if (HAS_OB3)
    set(CMAKE_CXX_FLAGS_RELEASE "${CMAKE_CXX_FLAGS_RELEASE} -Ob3")
elseif (HAS_O3)
    set(CMAKE_CXX_FLAGS_RELEASE "${CMAKE_CXX_FLAGS_RELEASE} -O3")
elseif(HAS_OB2)
    set(CMAKE_CXX_FLAGS_RELEASE "${CMAKE_CXX_FLAGS_RELEASE} -Ob2")
elseif(HAS_O2)
    set(CMAKE_CXX_FLAGS_RELEASE "${CMAKE_CXX_FLAGS_RELEASE} -O2")
endif()
set(CMAKE_CXX_FLAGS_RELEASE "${CMAKE_CXX_FLAGS_RELEASE} -DNDEBUG")
# OS settings
if (WIN32)
    if(OPENMP_FOUND)
        set(CMAKE_CXX_FLAGS_RELEASE "${CMAKE_CXX_FLAGS_RELEASE} -openmp:experimental")
    endif()
    set(CMAKE_CXX_FLAGS_RELEASE "${CMAKE_CXX_FLAGS_RELEASE} -MT")
    set(CMAKE_CXX_FLAGS_DEBUG "${CMAKE_CXX_FLAGS_DEBUG} -MTd")
endif()
# Directories
# =============================================================================
# Include Directories
include_directories("${CMAKE_SOURCE_DIR}/include")
include_directories("${CMAKE_SOURCE_DIR}/third_party")
include_directories("${GLEW_INCLUDE_DIRS}")
include_directories("${GLFW_INCLUDE_DIR}")
# src/CMakeLists.txt uses add_library(srt3d STATIC ...), which writes only a
# .lib. Build that library as a DLL and export its symbols for the examples.
set(BUILD_SHARED_LIBS ON)
set(CMAKE_WINDOWS_EXPORT_ALL_SYMBOLS ON)

function(add_library name)
    if("${ARGV1}" STREQUAL "STATIC")
        list(REMOVE_AT ARGN 0)
        _add_library(${name} SHARED ${ARGN})
    else()
        _add_library(${name} ${ARGN})
    endif()
endfunction()

message(STATUS "Building srt3d as a shared library (DLL)")

# Sub Directories
add_subdirectory(src)

# The camera implementation has to be part of srt3d. Attach it here as well,
# in case src/CMakeLists.txt is still the upstream file and only lists the
# Kinect source. A shared library also has to export these methods; hidden
# visibility would leave them out of the import library.
if(USE_REALSENSE)
    get_target_property(_srt3d_sources srt3d SOURCES)
    set(_has_realsense_src FALSE)
    foreach(_src IN LISTS _srt3d_sources)
        if(_src MATCHES "realsense_camera\\.cpp$")
            set(_has_realsense_src TRUE)
        endif()
    endforeach()
    if(NOT _has_realsense_src)
        target_sources(srt3d PRIVATE "${CMAKE_SOURCE_DIR}/src/realsense_camera.cpp")
        message(STATUS "Added src/realsense_camera.cpp to srt3d")
    endif()
    get_target_property(_srt3d_libs srt3d LINK_LIBRARIES)
    if(NOT _srt3d_libs MATCHES "realsense2::realsense2")
        target_link_libraries(srt3d PUBLIC realsense2::realsense2)
    endif()
endif()
get_target_property(_srt3d_type srt3d TYPE)
if(_srt3d_type STREQUAL "SHARED_LIBRARY")
    set_target_properties(srt3d PROPERTIES
        WINDOWS_EXPORT_ALL_SYMBOLS ON
        CXX_VISIBILITY_PRESET default)
    target_compile_definitions(srt3d PUBLIC SRT3D_SHARED)
endif()

add_subdirectory(examples)
