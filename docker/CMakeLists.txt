# Replication build of the dcbs Python extensions (Grids, MAPF).
# Same targets/flags as the upstream ../CMakeLists.txt, but:
#  - any Python 3 (upstream requires exactly 3.6),
#  - OR-tools found through its CMake config (upstream hardcodes /usr/local/lib/libortools.so
#    and has no include path for the OR-tools headers).
cmake_minimum_required(VERSION 3.16)
project(mapf_python CXX)
set(SRC ${CMAKE_CURRENT_SOURCE_DIR}/..)
find_package(Python3 REQUIRED COMPONENTS Interpreter Development)
find_package(pybind11 REQUIRED)
find_package(ortools CONFIG REQUIRED)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE "Release")
endif()
set(CMAKE_CXX_FLAGS_RELEASE "-O3")   # upstream: -O3, asserts kept

add_library(GRAPHLIB SHARED
  ${SRC}/cpp/grid_pathfinding/graph.cpp
  ${SRC}/cpp/grid_pathfinding/node.cpp
  ${SRC}/cpp/grid_pathfinding/pos.cpp)

add_library(MAPFLIB SHARED
  ${SRC}/cpp/mapf/paths.cpp   ${SRC}/cpp/mapf/solver.cpp  ${SRC}/cpp/mapf/whca.cpp
  ${SRC}/cpp/mapf/plan.cpp    ${SRC}/cpp/mapf/problem.cpp ${SRC}/cpp/mapf/hca.cpp
  ${SRC}/cpp/mapf/lib_cbs.cpp ${SRC}/cpp/mapf/ecbs.cpp    ${SRC}/cpp/mapf/cbdfs.cpp
  ${SRC}/cpp/mapf/ddm.cpp     ${SRC}/cpp/mapf/ddecbs.cpp  ${SRC}/cpp/mapf/greedy.cpp
  ${SRC}/cpp/mapf/maxflow.cpp)
target_link_libraries(MAPFLIB PUBLIC GRAPHLIB ortools::ortools)

pybind11_add_module(Grids ${SRC}/cpp/grid_pathfinding/wrapper.cpp)
target_link_libraries(Grids PRIVATE GRAPHLIB)
pybind11_add_module(MAPF ${SRC}/cpp/mapf/wrapper.cpp)
target_link_libraries(MAPF PRIVATE MAPFLIB GRAPHLIB)
set_target_properties(Grids MAPF GRAPHLIB MAPFLIB PROPERTIES INSTALL_RPATH "$ORIGIN;/opt/ortools/lib" BUILD_WITH_INSTALL_RPATH ON)
