# Builds the converter, server, client demo and benchmark in one image.
#
#   docker build -t sd-map-provider .
#   docker run --rm -v "$PWD/data:/data" sd-map-provider \
#       python3 tools/osm_to_tiles.py /data/Erlangen.osm.pbf /data/tiles
#   docker run --rm -p 50051:50051 -v "$PWD/data:/data" sd-map-provider
FROM ubuntu:24.04

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake \
        libgrpc++-dev libprotobuf-dev protobuf-compiler protobuf-compiler-grpc \
        flatbuffers-compiler libflatbuffers-dev \
        python3 python3-flatbuffers python3-pyosmium \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /app
COPY CMakeLists.txt ./
COPY schema schema
COPY proto proto
COPY include include
COPY src src
COPY bench bench
COPY tools tools

RUN cmake -S . -B build -DCMAKE_BUILD_TYPE=Release \
    && cmake --build build -j"$(nproc)" \
    && install -m 755 build/sd_map_server build/sd_map_client build/nearest_road_bench /usr/local/bin/ \
    && flatc --python -o tools/gen schema/map_tile.fbs

EXPOSE 50051
CMD ["sd_map_server", "--tiles", "/data/tiles", "--preload"]
