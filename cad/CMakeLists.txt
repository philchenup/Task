cmake_minimum_required(VERSION 3.16)
# VTK's imported MPI target requires the C language to be enabled.
project(pipe_axis LANGUAGES C CXX)

# Open CASCADE Technology 7.9. The 7.9 line's last published release is 7.9.3
# (tag V7_9_3). There is no V7_9_4 tag. Point CMAKE_PREFIX_PATH at a 7.9 install.

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(OpenCASCADE REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io visualization)

add_library(pipe_core
  src/elbow_pipe.cpp
  src/step_io.cpp
  src/centerline.cpp
  src/discrete_point.cpp
  src/render.cpp
)
target_include_directories(pipe_core PUBLIC
  src
  ${OpenCASCADE_INCLUDE_DIR}
  ${PCL_INCLUDE_DIRS}
)
target_link_libraries(pipe_core PUBLIC ${OpenCASCADE_LIBRARIES} ${PCL_LIBRARIES})
target_compile_definitions(pipe_core PUBLIC ${PCL_DEFINITIONS})
target_compile_definitions(pipe_core PUBLIC $<$<CXX_COMPILER_ID:Clang,GNU>:_USE_MATH_DEFINES>)

function(pipe_axis_binary target)
  add_executable(${target} ${ARGN})
  target_link_libraries(${target} PRIVATE pipe_core)
  set_target_properties(${target} PROPERTIES
    BUILD_RPATH "${OpenCASCADE_LIBRARY_DIR}"
    INSTALL_RPATH "${OpenCASCADE_LIBRARY_DIR}"
  )
endfunction()

pipe_axis_binary(pipe_axis src/main.cpp)
pipe_axis_binary(pipe_axis_test src/test_pipe_axis.cpp)

enable_testing()
add_test(NAME pipe_axis COMMAND pipe_axis_test)
