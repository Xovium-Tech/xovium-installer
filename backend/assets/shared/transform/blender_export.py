"""Blender background adapter: OBJ metres/FLU -> FBX with unit metadata."""
import sys
import json
from pathlib import Path
import bpy

arguments = sys.argv[sys.argv.index('--')+1:]
if arguments[0] == '--parts':
    scene = Path(arguments[1])
    outputs = [scene.parent / entry['animated_file'] for entry in json.loads(scene.read_text())['meshes']]
    jobs = [(output.with_suffix('.obj'), output) for output in outputs]
else:
    jobs = [tuple(map(Path, arguments))]
for source, output in jobs:
    bpy.ops.object.select_all(action='SELECT');bpy.ops.object.delete(use_global=False)
    # OBJ parts reuse material names. Remove orphan datablocks between jobs so
    # Blender does not suffix names that must match the original MTL sidecar.
    for material in list(bpy.data.materials):
        bpy.data.materials.remove(material)
    bpy.ops.wm.obj_import(filepath=str(source),forward_axis='Y',up_axis='Z')
    bpy.ops.object.select_all(action='SELECT')
    bpy.ops.object.transform_apply(location=True,rotation=True,scale=True)
    output.parent.mkdir(parents=True,exist_ok=True)
    bpy.ops.export_scene.fbx(filepath=str(output),use_selection=True,object_types={'MESH'},axis_forward='X',axis_up='Z',bake_anim=False,add_leaf_bones=False,path_mode='COPY',embed_textures=True,mesh_smooth_type='FACE')
