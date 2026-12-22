#!/usr/bin/env python3
"""Build a static, account-free neighbourhood for the Dynamic Terrain actor."""

import argparse
from collections import Counter
import json
from pathlib import Path

import numpy as np
import shapely
from shapely.geometry import shape
import trimesh

from cloud import swiss_crop, write_las
from terrain import Origin, Terrain, TERRARIUM


def buildings(bounds, release, output):
    from overturemaps import record_batch_reader
    from overturemaps.core import get_latest_release
    from overturemaps.writers import GeoJSONWriter

    release = release or get_latest_release()
    print(f"Reading Overture {release} buildings in {bounds}", flush=True)
    reader = record_batch_reader("building", bbox=bounds, release=release)
    if reader is None:
        raise RuntimeError("Could not read the Overture building dataset")
    with GeoJSONWriter(str(output)) as writer:
        for batch in reader:
            writer.write_batch(batch)
    return json.loads(output.read_text())["features"], release


def choose_height(properties, measured, fallback):
    if measured is not None:
        return measured, "lidar_estimate"
    if (properties.get("height") or 0) > 0:
        return properties["height"], "overture"
    if (properties.get("num_floors") or 0) > 0:
        return properties["num_floors"] * 3.0, "floor_estimate"
    return fallback, "assumed"


def extrude(polygon, height, bottom, terrain):
    # Follow the mesh at the perimeter and keep the roof level even on slopes.
    edge = shapely.segmentize(polygon.exterior, 5)
    heights = [terrain.height(x, y) for x, y in edge.coords[:-1]]
    level = float(np.median(heights))
    base = level + bottom if bottom > 0 else min(heights) - 0.5
    roof = max(level + height, max(heights) + 0.25)
    mesh = trimesh.creation.extrude_polygon(polygon, roof - base, engine="earcut")
    mesh.apply_translation([0, 0, base])
    return mesh, base, roof


def polygons(geometry):
    if geometry.is_empty:
        return
    if geometry.geom_type == "Polygon":
        yield geometry
    elif hasattr(geometry, "geoms"):
        for member in geometry.geoms:
            yield from polygons(member)


def model(features, terrain, half_size, survey, fallback):
    bounds = shapely.box(-half_size, -half_size, half_size, half_size)
    meshes, records = [], []
    skipped = Counter()
    for feature in features:
        props = feature["properties"]
        if props.get("is_underground"):
            skipped["underground"] += 1
            continue
        geo = shapely.transform(shape(feature["geometry"]), terrain.origin.local, interleaved=False)
        if not geo.is_valid:
            geo = shapely.make_valid(geo)
        for part, polygon in enumerate(polygons(geo)):
            # Keep entire footprints at the edge instead of creating artificial walls.
            if not bounds.intersects(polygon):
                skipped["outside"] += 1
                continue
            if polygon.area < 1:
                skipped["tiny"] += 1
                continue
            measured = survey.estimate(polygon) if survey else None
            height, source = choose_height(props, measured, fallback)
            bottom = max(0, props.get("min_height") or 0)
            if height <= bottom:
                skipped["no_usable_height"] += 1
                continue
            mesh, base, roof = extrude(polygon, height, bottom, terrain)
            meshes.append(mesh)
            records.append(dict(id=feature["id"], part=part, height_source=source,
                                height_m=round(height, 3), base_m=round(base, 3), roof_m=round(roof, 3),
                                triangles=len(mesh.faces)))
    return meshes, records, dict(skipped)


def write_models(meshes, output, sample_count):
    combined = trimesh.util.concatenate(meshes)
    # Duplicate vertices for flat walls, sharp roof edges and unambiguous colours.
    combined.unmerge_vertices()
    colours = np.full((len(combined.faces), 4), (214, 203, 184, 255), dtype=np.uint8)
    colours[combined.face_normals[:, 2] > 0.5] = (139, 131, 123, 255)
    combined.visual.vertex_colors = np.repeat(colours, 3, axis=0)
    if sample_count:
        weights = combined.area_faces.copy()
        weights[combined.face_normals[:, 2] < -0.5] = 0  # exclude the foundation cap
        points, faces = trimesh.sample.sample_surface(combined, sample_count,
                                                      face_weight=weights, seed=7)
        write_las(output / "synthetic-buildings.LAS", *points.T,
                  np.full(sample_count, 6, dtype=np.uint8), colours[faces, :3])
    # UE's glTF importer maps (X,Y,Z) to (X,Z,Y) and converts metres to cm.
    combined.vertices = combined.vertices[:, [1, 2, 0]]
    combined.vertex_normals = np.repeat(combined.face_normals, 3, axis=0)
    combined.export(output / "buildings.glb", include_normals=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--lat", type=float, default=47.397742)
    parser.add_argument("--lon", type=float, default=8.545594)
    parser.add_argument("--half-size", type=float, default=200, help="Half the square width in metres")
    parser.add_argument("--zoom", type=int, default=14, choices=range(10, 16))
    parser.add_argument("--cells", type=int, default=32, help="Actor CellsPerTile")
    parser.add_argument("--release", help="Overture release (default latest)")
    parser.add_argument("--fallback-height", type=float, default=6,
                        help="Metres for unknown heights. Set 0 to skip them.")
    parser.add_argument("--swiss-lidar", action="store_true", help="Include a measured Swiss COPC crop")
    parser.add_argument("--rgb", action="store_true", help="Colour Swiss points and save a SWISSIMAGE texture")
    parser.add_argument("--sample-buildings", type=int, default=0, metavar="N",
                        help="Also write N synthetic wall and roof points to a separate LAS")
    parser.add_argument("--output", type=Path, required=True, help="New or empty directory")
    args = parser.parse_args()
    if not (-85 <= args.lat <= 85 and -180 <= args.lon <= 180):
        parser.error("Use a valid Dynamic Terrain latitude and longitude.")
    if not 0 < args.half_size <= 15000 or not 8 <= args.cells <= 128:
        parser.error("Use 0 < half-size <= 15000 and 8 <= cells <= 128.")
    if not 0 <= args.fallback_height <= 1000 or args.sample_buildings < 0:
        parser.error("Use a nonnegative sample count and a fallback height in [0, 1000].")
    if args.rgb and not args.swiss_lidar:
        parser.error("--rgb needs --swiss-lidar")
    if args.swiss_lidar and args.half_size > 500:
        parser.error("This in-memory survey reader handles crops up to 1 km wide. Split larger surveys.")
    origin = Origin(args.lat, args.lon)
    bounds = origin.bounds(args.half_size)
    if bounds[0] < -180 or bounds[2] > 180 or bounds[1] < -85 or bounds[3] > 85:
        parser.error("Split areas crossing the antimeridian or the plugin latitude limit.")
    out = args.output
    if out.exists() and (not out.is_dir() or any(out.iterdir())):
        parser.error("Choose a new or empty output directory.")
    out.mkdir(parents=True, exist_ok=True)
    features, release = buildings(bounds, args.release, out / "footprints.geojson")
    terrain = Terrain(origin, args.zoom, args.cells)
    survey = None
    info = {
        "origin": {"latitude": args.lat, "longitude": args.lon}, "bbox_wgs84": bounds,
        "half_size_m": args.half_size,
        "zoom": args.zoom, "cells_per_tile": args.cells, "elevation_url": TERRARIUM,
        "raw_terrain_origin_m": terrain.zero, "mesh_ground_at_origin_m": terrain.height(0, 0),
        "overture_release": release, "features": len(features),
        "overture_datasets": sorted({s["dataset"] for f in features
                                     for s in f["properties"].get("sources") or [] if s.get("dataset")}),
        "features_with_height": sum((f["properties"].get("height") or 0) > 0 for f in features),
        "credits": ["© OpenStreetMap contributors, Overture Maps Foundation https://docs.overturemaps.org/attribution/ (ODbL 1.0)",
                    "Terrain Tiles © Mapzen https://github.com/tilezen/joerd/blob/master/docs/attribution.md"],
    }
    if args.swiss_lidar:
        survey, info["survey"] = swiss_crop(origin, args.half_size, out, args.rgb)
        info["credits"].append("©swisstopo https://www.swisstopo.admin.ch/en/terms-of-use-free-geodata-and-geoservices")
    meshes, records, info["skipped"] = model(features, terrain, args.half_size, survey, args.fallback_height)
    if meshes:
        write_models(meshes, out, args.sample_buildings)
    info["synthetic_building_points"] = args.sample_buildings if meshes else 0
    info["height_sources"] = dict(Counter(r["height_source"] for r in records))
    info["solids"] = len(meshes)
    print(json.dumps(info, indent=2, ensure_ascii=False))
    info["buildings"] = records
    (out / "scene.json").write_text(json.dumps(info, indent=2, ensure_ascii=False, allow_nan=False) + "\n")


if __name__ == "__main__":
    main()
