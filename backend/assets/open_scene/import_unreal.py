"""Run once via -ExecutePythonScript in UE 5.6.1. See README.md for the command."""

import json
import math
import os
from pathlib import Path
import re

import unreal


def import_asset(path, destination, factory=None):
    task = unreal.AssetImportTask()
    task.filename = str(path)
    task.destination_path = destination
    task.automated = True
    task.save = False
    task.replace_existing = False
    if factory is not None:
        task.factory = factory
    unreal.AssetToolsHelpers.get_asset_tools().import_asset_tasks([task])
    assets = task.get_objects()
    if not assets:
        raise RuntimeError(f"No assets imported from {path}")
    return assets


def photo_material(destination, texture, width_cm, roofs):
    """Top-down orthophoto in the actor frame. Blend to streaming at the edge."""
    if not math.isfinite(width_cm) or width_cm <= 0:
        raise ValueError("Invalid ortho extent")
    name = "M_OrthoRoofs" if roofs else "M_OrthoTerrain"
    material = unreal.AssetToolsHelpers.get_asset_tools().create_asset(
        name, destination, unreal.Material, unreal.MaterialFactoryNew())
    edit = unreal.MaterialEditingLibrary

    def node(cls, x, y):
        return edit.create_material_expression(material, cls, x, y)

    pos = node(unreal.MaterialExpressionWorldPosition, -850, -200)
    photo = node(unreal.MaterialExpressionTextureObject, -850, 0)
    photo.set_editor_property("texture", texture)
    inputs = {"PositionNE": (pos, "XY"), "Ortho": (photo, "")}
    code = f"""
        float2 offset = float2(PositionNE.y, -PositionNE.x) / {width_cm:.8f};
        float edge = max(abs(offset.x), abs(offset.y));
        float blend = saturate((0.5 - edge) * 50.0);
        float3 rgb = Texture2DSample(Ortho, OrthoSampler, offset + 0.5).rgb;
    """
    if roofs:
        inputs["Surface"] = (node(unreal.MaterialExpressionPixelNormalWS, -850, 300), "")
        code += """
            float3 wall = float3(0.48, 0.44, 0.39);
            float3 roof = lerp(float3(0.23, 0.21, 0.19), rgb, blend);
            return lerp(wall, roof, step(0.7, Surface.z));
        """
    else:
        stream = node(unreal.MaterialExpressionTextureSampleParameter2D, -850, 300)
        stream.set_editor_property("parameter_name", "TerrainTexture")
        stream.set_editor_property("texture", unreal.load_asset("/Engine/EngineResources/WhiteSquareTexture"))
        inputs["Tiles"] = (stream, "RGB")
        code += "return lerp(Tiles, rgb, blend);"
    blend = node(unreal.MaterialExpressionCustom, -400, 0)
    blend.set_editor_property("description", "Local orthophoto")
    blend.set_editor_property("code", code)
    pins = []
    for key in inputs:
        pin = unreal.CustomInput()
        pin.set_editor_property("input_name", key)
        pins.append(pin)
    blend.set_editor_property("inputs", pins)
    for pin, (expression, output) in inputs.items():
        if not edit.connect_material_expressions(expression, output, blend, pin):
            raise RuntimeError(f"Cannot connect {name} input {pin}")
    if not edit.connect_material_property(blend, "", unreal.MaterialProperty.MP_BASE_COLOR):
        raise RuntimeError(f"Cannot connect {name} to base color")
    rough = node(unreal.MaterialExpressionConstant, -350, 350)
    rough.set_editor_property("r", 0.95)
    edit.connect_material_property(rough, "", unreal.MaterialProperty.MP_ROUGHNESS)
    edit.recompile_material(material)
    return material


def import_scene(directory, info, destination, extra_clouds=None):
    if unreal.EditorAssetLibrary.does_directory_exist(destination):
        raise FileExistsError(f"Choose another scene directory name. {destination} already exists.")
    clouds = dict(extra_clouds or {})
    if info.get("survey"):
        clouds["survey.LAS"] = info["survey"]["points"]
    if info["synthetic_building_points"]:
        clouds["synthetic-buildings.LAS"] = info["synthetic_building_points"]
    if clouds:
        if not hasattr(unreal, "LidarPointCloudFactory"):
            raise RuntimeError("Enable LiDAR Point Cloud Support in this project.")
        # Explicit registration is needed in the Linux 5.6.1 editor. Keep the
        # reader alive for the lifetime of this standalone import process.
        reader = unreal.new_object(unreal.load_class(
            None, "/Script/LidarPointCloudRuntime.LidarPointCloudFileIO_LAS"))
        unreal.log(f"Using {reader.get_name()}")

    assets = []
    imported_clouds = {}
    mesh = None
    roof_material = None
    if info.get("survey", {}).get("ortho_size_px"):
        photo, = import_asset(directory / "ortho.png", destination)
        width = 200.0 * float(info["half_size_m"])
        assets.extend([photo, photo_material(destination, photo, width, False)])
        if info["solids"]:
            roof_material = photo_material(destination, photo, width, True)
            assets.append(roof_material)
    if info["solids"]:
        objects = import_asset(directory / "buildings.glb", destination)
        meshes = [a for a in objects if isinstance(a, unreal.StaticMesh)]
        if len(meshes) != 1:
            raise RuntimeError("Expected one static building mesh.")
        mesh = meshes[0]
        if roof_material is not None:
            mesh.set_material(0, roof_material)
        body = mesh.get_editor_property("body_setup")
        body.set_editor_property("collision_trace_flag", unreal.CollisionTraceFlag.CTF_USE_COMPLEX_AS_SIMPLE)
        unreal.log(f"OPEN_SCENE mesh {mesh.get_bounding_box()}")
        assets.extend(objects)

    for filename, count in clouds.items():
        cloud, = import_asset(directory / filename, destination, unreal.LidarPointCloudFactory())
        if cloud.get_num_points() != count:
            raise RuntimeError(f"{filename} imported {cloud.get_num_points()} of {count} points. "
                               "Use synchronous import and DuplicateHandling=Ignore.")
        cloud.restore_original_coordinates()
        # A fresh Linux 5.6.1 process may have no LAS handler at asset load.
        # A stored import path then asserts in SerializeImportSettings. Store
        # just the octree, with provenance in scene.json beside the input LAS.
        cloud.set_source_path("")
        unreal.log(f"OPEN_SCENE {filename} {cloud.get_num_points()} points {cloud.get_bounds()}")
        assets.append(cloud)
        imported_clouds[filename] = cloud

    for asset in assets:
        if not unreal.EditorAssetLibrary.save_loaded_asset(asset, only_if_is_dirty=False):
            raise RuntimeError(f"Failed to save {asset.get_path_name()}")
    unreal.log(f"OPEN_SCENE saved {len(assets)} assets in {destination}")
    return mesh, imported_clouds


def main():
    if "-executepythonscript=" not in unreal.SystemLibrary.get_command_line().lower():
        raise RuntimeError("Run import_unreal.sh in a separate editor process.")
    directory = Path(os.environ["XOVIUM_SCENE_DIRECTORY"]).resolve()
    info = json.loads((directory / "scene.json").read_text())
    name = re.sub("[^A-Za-z0-9_]", "_", directory.name)
    import_scene(directory, info, "/Game/OpenScene/" + name)


if __name__ == "__main__":
    main()
