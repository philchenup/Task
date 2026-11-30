cmake_minimum_required(VERSION 3.10)

# A Sparse Region-Based 3D Object Tracking Approach for the Real World
# =============================================================================
project(SRT3D)


# Options
# =============================================================================
option(USE_AZURE_KINECT "Use azure kinect"           OFF)


# Libraries
# =============================================================================
if (WIN32)
    set(GLEW_STATIC true)
    set(OpenCV_STATIC true)
    set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>")
endif()
   
find_package(Eigen3 3.3.2 REQUIRED)
find_package(OpenGL REQUIRED)

# Do not call find_package(GLEW). CMake 3.28 FindGLEW.cmake fails inside that
# call (missing GLEW_INCLUDE_DIRS / GLEW_LIBRARIES) and never reaches a later set().
set(GLEW_ROOT "E:/3rdParty/glew-2.3.0")
if(CMAKE_SIZEOF_VOID_P EQUAL 4)
    set(_GLEW_ARCH "Win32")
else()
    set(_GLEW_ARCH "x64")
endif()
set(_GLEW_LIB_DIR "${GLEW_ROOT}/lib/Release/${_GLEW_ARCH}")

set(GLEW_INCLUDE_DIR "${GLEW_ROOT}/include")
set(GLEW_INCLUDE_DIRS "${GLEW_INCLUDE_DIR}")
if(GLEW_STATIC)
    set(GLEW_USE_STATIC_LIBS TRUE)
    set(GLEW_LIBRARIES "${_GLEW_LIB_DIR}/glew32s.lib")
else()
    set(GLEW_USE_STATIC_LIBS FALSE)
    set(GLEW_LIBRARIES "${_GLEW_LIB_DIR}/glew32.lib")
endif()
set(GLEW_FOUND TRUE)

if(NOT EXISTS "${GLEW_INCLUDE_DIRS}/GL/glew.h")
    message(FATAL_ERROR "GLEW header not found: ${GLEW_INCLUDE_DIRS}/GL/glew.h")
endif()
if(NOT EXISTS "${GLEW_LIBRARIES}")
    message(FATAL_ERROR "GLEW library not found: ${GLEW_LIBRARIES}")
endif()

if(NOT TARGET GLEW::GLEW)
    add_library(GLEW::GLEW UNKNOWN IMPORTED)
    set_target_properties(GLEW::GLEW PROPERTIES
        IMPORTED_LOCATION "${GLEW_LIBRARIES}"
        INTERFACE_INCLUDE_DIRECTORIES "${GLEW_INCLUDE_DIRS}")
    if(GLEW_USE_STATIC_LIBS)
        set_property(TARGET GLEW::GLEW APPEND PROPERTY INTERFACE_COMPILE_DEFINITIONS GLEW_STATIC)
    endif()
    if(TARGET OpenGL::GL)
        set_property(TARGET GLEW::GLEW APPEND PROPERTY INTERFACE_LINK_LIBRARIES OpenGL::GL)
    endif()
endif()

message(STATUS "Using GLEW include: ${GLEW_INCLUDE_DIRS}")
message(STATUS "Using GLEW library: ${GLEW_LIBRARIES}")

# The official GLFW Windows binaries do not ship glfw3Config.cmake.
# lib-static-ucrt matches the /MT runtime selected above.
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

find_package(OpenCV 4.0.0 REQUIRED)
if(USE_AZURE_KINECT)
    find_package(K4A 1.3.0 REQUIRED)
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

# Sub Directories
add_subdirectory(src)
add_subdirectory(examples)
