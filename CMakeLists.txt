cmake_minimum_required(VERSION 3.16)
project(sd_map_provider LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(Threads REQUIRED)

# ---- FlatBuffers (header-only runtime + flatc) ------------------------------
find_program(FLATC flatc REQUIRED)
find_path(FLATBUFFERS_INCLUDE_DIR flatbuffers/flatbuffers.h REQUIRED)

set(GEN_DIR ${CMAKE_BINARY_DIR}/gen)
file(MAKE_DIRECTORY ${GEN_DIR})

set(FBS ${CMAKE_SOURCE_DIR}/schema/map_tile.fbs)
set(FBS_HDR ${GEN_DIR}/map_tile_generated.h)
add_custom_command(
  OUTPUT ${FBS_HDR}
  COMMAND ${FLATC} --cpp -o ${GEN_DIR} ${FBS}
  DEPENDS ${FBS}
  COMMENT "flatc: generating map_tile_generated.h")
add_custom_target(fbs_gen DEPENDS ${FBS_HDR})

# ---- Core library: tile store, cache, queries, health ------------------------
add_library(sdmap_core
  src/tile.cpp
  src/tile_cache.cpp
  src/map_queries.cpp
)
add_dependencies(sdmap_core fbs_gen)
target_include_directories(sdmap_core PUBLIC
  ${CMAKE_SOURCE_DIR}/include ${GEN_DIR} ${FLATBUFFERS_INCLUDE_DIR})
target_link_libraries(sdmap_core PUBLIC Threads::Threads)
