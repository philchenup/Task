cmake_minimum_required(VERSION 3.16)
project(shm_counter LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(Threads REQUIRED)

add_executable(counter_writer writer.cpp)
target_include_directories(counter_writer PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(counter_writer PRIVATE Threads::Threads)

add_executable(counter_reader reader.cpp)
target_include_directories(counter_reader PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(counter_reader PRIVATE Threads::Threads)

if (WIN32)
    target_compile_definitions(counter_writer PRIVATE UNICODE _UNICODE)
    target_compile_definitions(counter_reader PRIVATE UNICODE _UNICODE)
    target_link_libraries(counter_reader PRIVATE user32 gdi32 shell32)
    set_target_properties(counter_reader PROPERTIES WIN32_EXECUTABLE TRUE)
endif()

if (MSVC)
    target_compile_options(counter_writer PRIVATE /utf-8)
    target_compile_options(counter_reader PRIVATE /utf-8)
endif()
