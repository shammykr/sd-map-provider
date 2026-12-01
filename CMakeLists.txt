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
  src/health_monitor.cpp
)
add_dependencies(sdmap_core fbs_gen)
target_include_directories(sdmap_core PUBLIC
  ${CMAKE_SOURCE_DIR}/include ${GEN_DIR} ${FLATBUFFERS_INCLUDE_DIR})
target_link_libraries(sdmap_core PUBLIC Threads::Threads)

# ---- gRPC / Protobuf ---------------------------------------------------------
find_package(Protobuf CONFIG QUIET)
if(NOT Protobuf_FOUND)
  find_package(Protobuf REQUIRED)
endif()
find_package(gRPC CONFIG REQUIRED)
find_program(GRPC_CPP_PLUGIN grpc_cpp_plugin REQUIRED)
if(TARGET protobuf::protoc)
  set(PROTOC $<TARGET_FILE:protobuf::protoc>)
else()
  find_program(PROTOC protoc REQUIRED)
endif()

set(PROTO ${CMAKE_SOURCE_DIR}/proto/map_provider.proto)
set(PROTO_SRCS
  ${GEN_DIR}/map_provider.pb.cc ${GEN_DIR}/map_provider.pb.h
  ${GEN_DIR}/map_provider.grpc.pb.cc ${GEN_DIR}/map_provider.grpc.pb.h)
add_custom_command(
  OUTPUT ${PROTO_SRCS}
  COMMAND ${PROTOC} -I ${CMAKE_SOURCE_DIR}/proto
          --cpp_out=${GEN_DIR} --grpc_out=${GEN_DIR}
          --plugin=protoc-gen-grpc=${GRPC_CPP_PLUGIN} ${PROTO}
  DEPENDS ${PROTO}
  COMMENT "protoc: generating gRPC stubs")

add_library(sdmap_proto ${PROTO_SRCS})
target_include_directories(sdmap_proto PUBLIC ${GEN_DIR})
target_link_libraries(sdmap_proto PUBLIC gRPC::grpc++ protobuf::libprotobuf)

add_executable(sd_map_server src/server_main.cpp src/map_service.cpp)
target_link_libraries(sd_map_server PRIVATE sdmap_core sdmap_proto)

add_executable(sd_map_client src/client_demo.cpp)
target_link_libraries(sd_map_client PRIVATE sdmap_proto)

# ---- Benchmark ---------------------------------------------------------------
add_executable(nearest_road_bench bench/nearest_road_bench.cpp)
target_link_libraries(nearest_road_bench PRIVATE sdmap_core)
