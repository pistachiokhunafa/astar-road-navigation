#!/usr/bin/env python3
"""Download a drivable road network from Overture Maps and write it as a DIMACS-style graph.

Output (in --out directory):
  <name>.co   node coordinates   v <id> <lon*1e6> <lat*1e6>
  <name>.d.gr directed arcs, weight = length in metres (rounded up, >=1)
  <name>.t.gr directed arcs, weight = free-flow travel time in deciseconds (rounded up, >=1)
  <name>.meta.json  release, bbox, counts

Intersections ("connectors" in Overture) become nodes; every road segment between two consecutive
connectors becomes an edge whose length is the haversine length of its polyline. One-way roads become
a single arc; all others become two arcs. Only the largest strongly connected component is kept so
every query has an answer.

Data: Overture Maps Foundation transportation theme (derived from OpenStreetMap, ODbL).
"""
import argparse, json, math, sys
from collections import defaultdict

import pyarrow.compute as pc
import pyarrow.dataset as ds
import pyarrow.fs as fs
import shapely

DRIVABLE = {"motorway", "trunk", "primary", "secondary", "tertiary", "residential",
            "living_street", "unclassified", "service"}
# Free-flow speed (km/h) by road class, used when the segment has no speed limit.
DEFAULT_KMH = {"motorway": 80, "trunk": 60, "primary": 50, "secondary": 40, "tertiary": 35,
               "residential": 25, "living_street": 15, "unclassified": 25, "service": 15}
R_EARTH = 6371008.8


def haversine(lon1, lat1, lon2, lat2):
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dp, dl = p2 - p1, math.radians(lon2 - lon1)
    a = math.sin(dp / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2
    return 2 * R_EARTH * math.asin(math.sqrt(min(1.0, a)))


def polyline_prefix(coords):
    out = [0.0]
    for (x1, y1), (x2, y2) in zip(coords, coords[1:]):
        out.append(out[-1] + haversine(x1, y1, x2, y2))
    return out


def point_at(coords, prefix, frac):
    """Return (lon, lat) at fraction `frac` of the polyline length."""
    total = prefix[-1]
    if total == 0:
        return coords[0]
    target = frac * total
    for i in range(1, len(prefix)):
        if prefix[i] >= target:
            seg = prefix[i] - prefix[i - 1]
            t = 0 if seg == 0 else (target - prefix[i - 1]) / seg
            (x1, y1), (x2, y2) = coords[i - 1], coords[i]
            return (x1 + t * (x2 - x1), y1 + t * (y2 - y1))
    return coords[-1]


def oneway(restrictions):
    """Return +1 if travel only forward is allowed, -1 if only backward, 0 if both."""
    if not restrictions:
        return 0
    for r in restrictions:
        if r.get("access_type") != "denied" or r.get("between"):
            continue
        when = r.get("when") or {}
        modes = when.get("mode")
        if modes and not ({"vehicle", "motor_vehicle", "car"} & set(modes)):
            continue
        if when.get("heading") == "backward":
            return +1
        if when.get("heading") == "forward":
            return -1
    return 0


def speed_kmh(cls, limits):
    for s in limits or []:
        if s.get("between"):
            continue
        mx = s.get("max_speed")
        if mx and mx.get("value"):
            v = mx["value"] * (1.609344 if mx.get("unit") == "mph" else 1.0)
            if 5 <= v <= 150:
                return v
    return DEFAULT_KMH[cls]


def largest_scc(n, arcs):
    """Iterative Kosaraju; returns a boolean mask of nodes in the largest SCC."""
    fwd, rev = defaultdict(list), defaultdict(list)
    for u, v, *_ in arcs:
        fwd[u].append(v)
        rev[v].append(u)
    seen, order = [False] * n, []
    for s in range(n):
        if seen[s]:
            continue
        seen[s] = True
        stack = [(s, iter(fwd[s]))]
        while stack:
            node, it = stack[-1]
            nxt = next(it, None)
            if nxt is None:
                order.append(node)
                stack.pop()
            elif not seen[nxt]:
                seen[nxt] = True
                stack.append((nxt, iter(fwd[nxt])))
    comp, c = [-1] * n, 0
    for s in reversed(order):
        if comp[s] != -1:
            continue
        comp[s] = c
        stack = [s]
        while stack:
            x = stack.pop()
            for y in rev[x]:
                if comp[y] == -1:
                    comp[y] = c
                    stack.append(y)
        c += 1
    sizes = defaultdict(int)
    for x in comp:
        sizes[x] += 1
    best = max(sizes, key=sizes.get)
    return [x == best for x in comp]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--release", default="2026-11-18.0")
    ap.add_argument("--bbox", default="77.05,28.50,77.35,28.75", help="minlon,minlat,maxlon,maxlat")
    ap.add_argument("--name", default="delhi")
    ap.add_argument("--out", default="data")
    a = ap.parse_args()
    x0, y0, x1, y1 = map(float, a.bbox.split(","))

    s3 = fs.S3FileSystem(anonymous=True, region="us-west-2")
    base = f"overturemaps-us-west-2/release/{a.release}/theme=transportation/type=segment/"
    dset = ds.dataset(base, filesystem=s3, format="parquet")
    f = ((pc.field("bbox", "xmin") >= x0) & (pc.field("bbox", "xmax") <= x1) &
         (pc.field("bbox", "ymin") >= y0) & (pc.field("bbox", "ymax") <= y1) &
         (pc.field("subtype") == "road"))
    cols = ["id", "class", "connectors", "geometry", "access_restrictions", "speed_limits"]
    print("scanning Overture segments ...", file=sys.stderr)
    tbl = dset.to_table(columns=cols, filter=f)
    print(f"{tbl.num_rows} road segments in bbox", file=sys.stderr)

    node_id, coords_out, arcs = {}, [], []

    def nid(cid, lonlat):
        if cid not in node_id:
            node_id[cid] = len(coords_out)
            coords_out.append(lonlat)
        return node_id[cid]

    rows = tbl.to_pylist()
    geoms = shapely.from_wkb([r["geometry"] for r in rows])
    kept = 0
    for r, g in zip(rows, geoms):
        if r["class"] not in DRIVABLE or not r["connectors"] or len(r["connectors"]) < 2:
            continue
        coords = list(g.coords)
        prefix = polyline_prefix(coords)
        total = prefix[-1]
        direction = oneway(r["access_restrictions"])
        kmh = speed_kmh(r["class"], r["speed_limits"])
        conns = sorted(r["connectors"], key=lambda c: c["at"])
        kept += 1
        for c1, c2 in zip(conns, conns[1:]):
            length = (c2["at"] - c1["at"]) * total
            u = nid(c1["connector_id"], point_at(coords, prefix, c1["at"]))
            v = nid(c2["connector_id"], point_at(coords, prefix, c2["at"]))
            if u == v:
                continue
            # Never shorter than the straight line between the endpoints, so that the
            # great-circle heuristic stays a lower bound; round up for the same reason.
            length = max(length, haversine(*coords_out[u], *coords_out[v]))
            d = max(1, math.ceil(length))
            t = max(1, math.ceil(length / (kmh / 3.6) * 10))  # deciseconds
            if direction >= 0:
                arcs.append((u, v, d, t))
            if direction <= 0:
                arcs.append((v, u, d, t))
    n = len(coords_out)
    print(f"{kept} drivable segments -> {n} nodes, {len(arcs)} arcs", file=sys.stderr)

    keep = largest_scc(n, arcs)
    remap, new_coords = {}, []
    for old in range(n):
        if keep[old]:
            remap[old] = len(new_coords)
            new_coords.append(coords_out[old])
    # keep the cheapest arc between each ordered pair
    best = {}
    for u, v, d, t in arcs:
        if keep[u] and keep[v]:
            k = (remap[u], remap[v])
            if k not in best or d < best[k][0]:
                best[k] = (d, t)
    final = sorted((u, v, d, t) for (u, v), (d, t) in best.items())
    n2, m2 = len(new_coords), len(final)
    print(f"largest SCC: {n2} nodes, {m2} arcs", file=sys.stderr)

    import os
    os.makedirs(a.out, exist_ok=True)
    p = os.path.join(a.out, a.name)
    src = f"c Overture Maps {a.release} transportation (OpenStreetMap contributors, ODbL); bbox {a.bbox}\n"
    with open(p + ".co", "w") as fh:
        fh.write(src + f"p aux sp co {n2}\n")
        for i, (lon, lat) in enumerate(new_coords, 1):
            fh.write(f"v {i} {round(lon * 1e6)} {round(lat * 1e6)}\n")
    for suffix, idx, unit in ((".d.gr", 2, "metres"), (".t.gr", 3, "deciseconds")):
        with open(p + suffix, "w") as fh:
            fh.write(src + f"c weights in {unit}\np sp {n2} {m2}\n")
            for row in final:
                fh.write(f"a {row[0] + 1} {row[1] + 1} {row[idx]}\n")
    meta = dict(release=a.release, bbox=[x0, y0, x1, y1], segments=kept, nodes=n2, arcs=m2,
                raw_nodes=n, raw_arcs=len(arcs))
    with open(p + ".meta.json", "w") as fh:
        json.dump(meta, fh, indent=2)
    print(json.dumps(meta))


if __name__ == "__main__":
    main()
