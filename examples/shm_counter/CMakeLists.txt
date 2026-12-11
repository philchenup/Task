cmake_minimum_required(VERSION 3.16)
project(shm_counter LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_AUTOMOC ON)

find_package(Threads REQUIRED)
find_package(Qt6 REQUIRED COMPONENTS Widgets)

add_executable(counter_writer writer.cpp)
target_include_directories(counter_writer PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(counter_writer PRIVATE Threads::Threads)

add_executable(counter_reader
    reader/main.cpp
    reader/MainWindow.cpp
    reader/MainWindow.h
)
target_include_directories(counter_reader PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(counter_reader PRIVATE Qt6::Widgets Threads::Threads)

if (WIN32)
    target_compile_definitions(counter_writer PRIVATE UNICODE _UNICODE)
    target_compile_definitions(counter_reader PRIVATE UNICODE _UNICODE)
endif()
