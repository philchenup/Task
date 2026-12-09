cmake_minimum_required(VERSION 3.16)
project(remove_overlapped_objects LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CT_BASE_INCLUDE_DIR)
    message(FATAL_ERROR
        "Set -DCT_BASE_INCLUDE_DIR=<dir> to the directory that contains base/cloud.h")
endif()

find_package(PCL CONFIG REQUIRED COMPONENTS common kdtree search)
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs)
find_package(Qt5 REQUIRED COMPONENTS Core)

add_library(remove_overlapped_objects STATIC
    remove_overlapped_objects.cpp
)
target_include_directories(remove_overlapped_objects PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CT_BASE_INCLUDE_DIR}
)
target_link_libraries(remove_overlapped_objects PUBLIC
    ${PCL_LIBRARIES}
    ${OpenCV_LIBS}
    Qt5::Core
)
target_include_directories(remove_overlapped_objects PUBLIC ${PCL_INCLUDE_DIRS})
target_compile_definitions(remove_overlapped_objects PUBLIC ${PCL_DEFINITIONS})
target_compile_options(remove_overlapped_objects PRIVATE -Wall -Wextra -Wno-unused-parameter)

add_executable(remove_overlapped_objects_example
    remove_overlapped_objects_example.cpp
)
target_link_libraries(remove_overlapped_objects_example PRIVATE remove_overlapped_objects)
target_compile_options(remove_overlapped_objects_example PRIVATE -Wall -Wextra -Wno-unused-parameter)
