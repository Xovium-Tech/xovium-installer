"""Author Xovium levels once in UE's Python commandlet, without starting PX4."""
import json
import os
from pathlib import Path
import re
import sys

import unreal

sys.path.insert(0, str(Path(__file__).resolve().parent))
from import_unreal import import_scene


def building_material(folder):
    """Lit roof and wall colours for the procedural meshes, even at an empty origin."""
    mat = unreal.AssetToolsHelpers.get_asset_tools().create_asset(
        'M_StreamBuildings', folder, unreal.Material, unreal.MaterialFactoryNew())
    edit = unreal.MaterialEditingLibrary
    color = edit.create_material_expression(mat, unreal.MaterialExpressionVertexColor, -300, 0)
    if not edit.connect_material_property(color, '', unreal.MaterialProperty.MP_BASE_COLOR):
        raise RuntimeError('Cannot connect building colours')
    edit.recompile_material(mat)
    if not unreal.EditorAssetLibrary.save_loaded_asset(mat, only_if_is_dirty=False):
        raise RuntimeError('Cannot save the streamed building material')


def cloud_actor(actors, cloud, name):
    actor = actors.spawn_actor_from_class(unreal.LidarPointCloudActor, unreal.Vector())
    actor.set_actor_label(name)
    component = actor.get_component_by_class(unreal.LidarPointCloudComponent)
    component.set_point_cloud(cloud)
    component.set_collision_profile_name('NoCollision')
    component.set_editor_property('gain', unreal.Vector4(0.65, 0.65, 0.65, 1.0))


def main():
    source = Path(os.environ['XOVIUM_SCENE_DIRECTORY'])
    if not re.fullmatch(r'[A-Za-z0-9_]+', source.name):
        raise ValueError('Unexpected scene folder name')
    info = json.loads((source / 'scene.json').read_text())
    folder = '/Game/OpenScene/' + source.name
    trees = info.get('vegetation_points', 0)
    mesh, clouds = import_scene(source, info, folder, {'vegetation.LAS': trees} if trees else {})
    building_material(folder)
    levels = unreal.EditorLoadingAndSavingUtils
    actors = unreal.get_editor_subsystem(unreal.EditorActorSubsystem)
    # PX4GameMode creates the terrain, atmosphere and vehicle after loading this map.
    world = levels.new_blank_map(False)
    if mesh:
        actor = actors.spawn_actor_from_class(unreal.StaticMeshActor, unreal.Vector())
        actor.static_mesh_component.set_static_mesh(mesh)
        actor.static_mesh_component.set_collision_profile_name('BlockAll')
        actor.set_actor_label('Overture buildings')
    if trees:
        cloud_actor(actors, clouds['vegetation.LAS'], 'Survey vegetation')
    if not levels.save_map(world, folder + '/Simulation'):
        raise RuntimeError('Cannot save the Xovium terrain overlay')

    # Keep measured ground out of physics and the synthetic walls out of the flight view.
    world = levels.new_blank_map(False)
    if info.get('survey'):
        cloud_actor(actors, clouds['survey.LAS'], 'Measured LiDAR')
    elif info.get('synthetic_building_points'):
        cloud_actor(actors, clouds['synthetic-buildings.LAS'], 'Synthetic building samples')
    if not levels.save_map(world, folder + '/PointCloudView'):
        raise RuntimeError('Cannot save the survey inspection map')
    unreal.log(f'OPEN_SCENE maps saved in {folder}')


main()
