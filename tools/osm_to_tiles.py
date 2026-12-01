#!/usr/bin/env python3
"""Convert an OpenStreetMap extract into SD map tiles (FlatBuffers).

Reads an .osm.pbf (needs pyosmium) or .osm XML file, keeps drivable ways and
writes one FlatBuffers file per fixed-size grid tile (schema/map_tile.fbs):

    tile_<id>.bin   nodes, directed edges and a grid spatial index
    manifest.txt    tile set metadata (created time, tile size, bounds, counts)

Usage:
    python3 tools/osm_to_tiles.py data/Erlangen.osm.pbf data/tiles
"""

import argparse
import math
import os
import re
import subprocess
import sys
import time
from collections import defaultdict

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
GEN_DIR = os.path.join(ROOT, "tools", "gen")


def import_schema():
    """Import the flatc-generated Python module, generating it if needed."""
    if not os.path.isdir(os.path.join(GEN_DIR, "sdmap")):
        subprocess.check_call(["flatc", "--python", "-o", GEN_DIR,
                               os.path.join(ROOT, "schema", "map_tile.fbs")])
    sys.path.insert(0, GEN_DIR)
    import flatbuffers  # noqa: F401
    from sdmap.fb import Tile, Node, Edge  # noqa: F401
    return flatbuffers, Tile, Node, Edge


# --------------------------------------------------------------------------
# Road filtering and attributes
# --------------------------------------------------------------------------

# highway tag -> (RoadClass enum value, default speed km/h)
ROAD_CLASSES = {
    "motorway": (0, 130), "motorway_link": (0, 80),
    "trunk": (1, 100), "trunk_link": (1, 60),
    "primary": (2, 80), "primary_link": (2, 50),
    "secondary": (3, 70), "secondary_link": (3, 50),
    "tertiary": (4, 60), "tertiary_link": (4, 40),
    "unclassified": (5, 50),
    "residential": (6, 30),
    "living_street": (7, 7),
    "service": (8, 20),
    "road": (9, 40),
}

ZONE_SPEEDS = {"urban": 50, "rural": 100, "motorway": 130, "living_street": 7,
               "walk": 7, "none": 130}


def is_drivable(tags):
    hw = tags.get("highway")
    if hw not in ROAD_CLASSES:
        return False
    if tags.get("area") == "yes":
        return False
    if tags.get("access") in ("no", "private") and tags.get("motor_vehicle") not in ("yes", "designated"):
        return False
    if tags.get("motor_vehicle") == "no" or tags.get("motorcar") == "no":
        return False
    if hw == "service" and tags.get("service") in ("parking_aisle", "driveway", "drive-through"):
        return False
    return True


def parse_speed(value, default):
    if not value:
        return default
    m = re.match(r"^\s*(\d+(?:\.\d+)?)\s*(mph)?", value)
    if m:
        v = float(m.group(1))
        if m.group(2):
            v *= 1.609
        return max(1, min(255, int(round(v))))
    zone = value.split(":")[-1]
    return ZONE_SPEEDS.get(zone, default)


def oneway_dir(tags):
    """+1 forward only, -1 reverse only, 0 both directions."""
    ow = tags.get("oneway")
    if ow in ("yes", "true", "1"):
        return 1
    if ow == "-1" or ow == "reverse":
        return -1
    if ow == "no":
        return 0
    if tags.get("highway") in ("motorway", "motorway_link") or tags.get("junction") in ("roundabout", "circular"):
        return 1
    return 0


def haversine_m(lat1, lon1, lat2, lon2):
    r = 6371008.8
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dp, dl = p2 - p1, math.radians(lon2 - lon1)
    a = math.sin(dp / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2
    return 2 * r * math.asin(math.sqrt(a))


# --------------------------------------------------------------------------
# OSM readers: each yields (way_id, tags, [(node_id, lat, lon), ...])
# --------------------------------------------------------------------------

def read_ways_osmium(path):
    import osmium

    ways = []

    class Handler(osmium.SimpleHandler):
        def way(self, w):
            tags = {t.k: t.v for t in w.tags}
            if not is_drivable(tags):
                return
            pts = []
            for n in w.nodes:
                if n.location.valid():
                    pts.append((n.ref, n.location.lat, n.location.lon))
            if len(pts) >= 2:
                ways.append((w.id, tags, pts))

    Handler().apply_file(path, locations=True)
    return ways


def read_ways_xml(path):
    import xml.etree.ElementTree as ET

    coords = {}
    ways = []
    for _, el in ET.iterparse(path, events=("end",)):
        if el.tag == "node":
            coords[int(el.get("id"))] = (float(el.get("lat")), float(el.get("lon")))
            el.clear()
        elif el.tag == "way":
            tags = {t.get("k"): t.get("v") for t in el.findall("tag")}
            if is_drivable(tags):
                pts = []
                for nd in el.findall("nd"):
                    ref = int(nd.get("ref"))
                    if ref in coords:
                        pts.append((ref, *coords[ref]))
                if len(pts) >= 2:
                    ways.append((int(el.get("id")), tags, pts))
            el.clear()
    return ways


def read_ways(path):
    if path.endswith(".pbf"):
        return read_ways_osmium(path)
    try:
        return read_ways_osmium(path)
    except ImportError:
        return read_ways_xml(path)


# --------------------------------------------------------------------------
# Tiling
# --------------------------------------------------------------------------

class Grid:
    def __init__(self, tile_size_deg, grid_dim):
        self.size = tile_size_deg
        self.dim = grid_dim
        self.cols = int(round(360.0 / tile_size_deg))

    def tile_rc(self, lat, lon):
        return int(math.floor((lat + 90.0) / self.size)), int(math.floor((lon + 180.0) / self.size))

    def tile_id(self, row, col):
        return row * self.cols + col

    def origin(self, row, col):
        return row * self.size - 90.0, col * self.size - 180.0


def build_edges(ways):
    """Turn ways into directed edges (one per consecutive node pair and direction)."""
    edges = []
    for way_id, tags, pts in ways:
        rc, default_speed = ROAD_CLASSES[tags["highway"]]
        speed = parse_speed(tags.get("maxspeed"), default_speed)
        direction = oneway_dir(tags)
        for (a, alat, alon), (b, blat, blon) in zip(pts, pts[1:]):
            if a == b:
                continue
            length = haversine_m(alat, alon, blat, blon)
            if direction >= 0:
                edges.append((way_id, a, b, alat, alon, blat, blon, length, speed, rc))
            if direction <= 0:
                edges.append((way_id, b, a, blat, blon, alat, alon, length, speed, rc))
    return edges


def write_tile(fb, Tile, Node, Edge, out_dir, grid, row, col, nodes, owned, ghosts, created):
    """Serialize one tile. nodes: {id: (lat, lon)}; owned/ghosts: lists of edge tuples."""
    min_lat, min_lon = grid.origin(row, col)
    dim = grid.dim
    cell = grid.size / dim

    owned.sort(key=lambda e: e[1])
    all_edges = owned + ghosts

    # CSR: first_edge / edge_count per node (nodes sorted by id).
    node_ids = sorted(nodes)
    first = {}
    for i, e in enumerate(owned):
        if e[1] not in first:
            first[e[1]] = [i, 0]
        first[e[1]][1] += 1

    # Spatial index: an edge goes into every cell its bounding box touches.
    cells = defaultdict(list)
    for i, e in enumerate(all_edges):
        lat0, lat1 = sorted((e[3], e[5]))
        lon0, lon1 = sorted((e[4], e[6]))
        r0 = max(0, int((lat0 - min_lat) / cell))
        r1 = min(dim - 1, int((lat1 - min_lat) / cell))
        c0 = max(0, int((lon0 - min_lon) / cell))
        c1 = min(dim - 1, int((lon1 - min_lon) / cell))
        for r in range(r0, r1 + 1):
            for c in range(c0, c1 + 1):
                cells[r * dim + c].append(i)
    offsets, flat = [0], []
    for c in range(dim * dim):
        flat.extend(cells.get(c, ()))
        offsets.append(len(flat))

    b = fb.Builder(1024 + 64 * len(all_edges) + 40 * len(node_ids) + 4 * len(flat))

    def uint_vector(start_fn, values):
        start_fn(b, len(values))
        for v in reversed(values):
            b.PrependUint32(v)
        return b.EndVector()

    off_vec = uint_vector(Tile.TileStartCellOffsetsVector, offsets)
    cell_vec = uint_vector(Tile.TileStartCellEdgesVector, flat)

    Tile.TileStartEdgesVector(b, len(all_edges))
    for e in reversed(all_edges):
        Edge.CreateEdge(b, e[0], e[1], e[2], e[3], e[4], e[5], e[6], e[7], e[8], e[9])
    edge_vec = b.EndVector()

    Tile.TileStartNodesVector(b, len(node_ids))
    for nid in reversed(node_ids):
        lat, lon = nodes[nid]
        fe, cnt = first.get(nid, (0, 0))
        Node.CreateNode(b, nid, lat, lon, fe, cnt)
    node_vec = b.EndVector()

    tid = grid.tile_id(row, col)
    Tile.TileStart(b)
    Tile.TileAddTileId(b, tid)
    Tile.TileAddRow(b, row)
    Tile.TileAddCol(b, col)
    Tile.TileAddTileSizeDeg(b, grid.size)
    Tile.TileAddMinLat(b, min_lat)
    Tile.TileAddMinLon(b, min_lon)
    Tile.TileAddCreatedUnix(b, created)
    Tile.TileAddNodes(b, node_vec)
    Tile.TileAddEdges(b, edge_vec)
    Tile.TileAddOwnedEdgeCount(b, len(owned))
    Tile.TileAddGridDim(b, dim)
    Tile.TileAddCellOffsets(b, off_vec)
    Tile.TileAddCellEdges(b, cell_vec)
    b.Finish(Tile.TileEnd(b), file_identifier=b"SDMT")

    path = os.path.join(out_dir, "tile_%d.bin" % tid)
    with open(path + ".tmp", "wb") as f:
        f.write(b.Output())
    os.replace(path + ".tmp", path)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("input", help=".osm.pbf or .osm file")
    ap.add_argument("out_dir", help="output directory for tile_<id>.bin files")
    ap.add_argument("--tile-size", type=float, default=0.05, help="tile edge length in degrees (default 0.05)")
    ap.add_argument("--grid-dim", type=int, default=64, help="spatial index cells per tile side (default 64)")
    args = ap.parse_args()

    fb, Tile, Node, Edge = import_schema()
    os.makedirs(args.out_dir, exist_ok=True)
    t0 = time.time()

    ways = read_ways(args.input)
    edges = build_edges(ways)
    print("read %d drivable ways -> %d directed edges (%.1fs)" % (len(ways), len(edges), time.time() - t0))

    grid = Grid(args.tile_size, args.grid_dim)
    tile_nodes = defaultdict(dict)    # (row, col) -> {node_id: (lat, lon)}
    tile_owned = defaultdict(list)
    tile_ghost = defaultdict(list)
    for way_id, tags, pts in ways:
        for nid, lat, lon in pts:
            tile_nodes[grid.tile_rc(lat, lon)][nid] = (lat, lon)
    for e in edges:
        home = grid.tile_rc(e[3], e[4])
        tile_owned[home].append(e)
        # Ghost copies in every other tile the edge's bounding box touches.
        r0, c0 = grid.tile_rc(min(e[3], e[5]), min(e[4], e[6]))
        r1, c1 = grid.tile_rc(max(e[3], e[5]), max(e[4], e[6]))
        for r in range(r0, r1 + 1):
            for c in range(c0, c1 + 1):
                if (r, c) != home:
                    tile_ghost[(r, c)].append(e)

    # Clear out tiles from a previous run so the set stays consistent.
    for name in os.listdir(args.out_dir):
        if name.startswith("tile_") and name.endswith(".bin"):
            os.remove(os.path.join(args.out_dir, name))

    created = int(time.time())
    keys = sorted(set(tile_nodes) | set(tile_ghost))
    n_nodes = sum(len(v) for v in tile_nodes.values())
    for row, col in keys:
        write_tile(fb, Tile, Node, Edge, args.out_dir, grid, row, col,
                   tile_nodes.get((row, col), {}), tile_owned.get((row, col), []),
                   tile_ghost.get((row, col), []), created)

    lats = [p[1] for _, _, pts in ways for p in pts]
    lons = [p[2] for _, _, pts in ways for p in pts]
    with open(os.path.join(args.out_dir, "manifest.txt"), "w") as f:
        f.write("source=%s\n" % os.path.basename(args.input))
        f.write("created_unix=%d\n" % created)
        f.write("tile_size_deg=%.9g\n" % args.tile_size)
        f.write("grid_dim=%d\n" % args.grid_dim)
        f.write("tiles=%d\n" % len(keys))
        f.write("nodes=%d\n" % n_nodes)
        f.write("edges=%d\n" % len(edges))
        f.write("ways=%d\n" % len(ways))
        f.write("bbox=%.7f,%.7f,%.7f,%.7f\n" % (min(lats), min(lons), max(lats), max(lons)))
    print("wrote %d tiles (%d nodes, %d edges) to %s in %.1fs"
          % (len(keys), n_nodes, len(edges), args.out_dir, time.time() - t0))


if __name__ == "__main__":
    main()
