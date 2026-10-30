"""Author missing native sensor materials in Unreal Editor; preserve edited assets."""
from pathlib import Path
import unreal


def create_brown_material(folder):
    """Per-capture Ogre Brown lookup; never installed on the player viewport."""
    material = unreal.AssetToolsHelpers.get_asset_tools().create_asset(
        'M_SensorBrownDistortion', folder, unreal.Material, unreal.MaterialFactoryNew())
    material.set_editor_property('material_domain', unreal.MaterialDomain.MD_POST_PROCESS)
    material.set_editor_property('blendable_location', unreal.BlendableLocation.BL_SCENE_COLOR_AFTER_TONEMAPPING)
    library = unreal.MaterialEditingLibrary
    def inputs(names):
        values = []
        for name in names:
            value = unreal.CustomInput()
            value.set_editor_property('input_name', name)
            values.append(value)
        return values
    screen = library.create_material_expression(material, unreal.MaterialExpressionScreenPosition, -900, 0)
    crop = library.create_material_expression(material, unreal.MaterialExpressionVectorParameter, -900, 150)
    crop.set_editor_property('parameter_name', 'CropScale')
    crop.set_editor_property('default_value', unreal.LinearColor(1, 1, 0, 0))
    uv = library.create_material_expression(material, unreal.MaterialExpressionCustom, -650, 0)
    uv.set_editor_property('output_type', unreal.CustomMaterialOutputType.CMOT_FLOAT2)
    uv.set_editor_property('inputs', inputs(('UV', 'Crop')))
    uv.set_editor_property('code', 'return (UV.xy - 0.5) * Crop.xy + 0.5;')
    sample = library.create_material_expression(material, unreal.MaterialExpressionTextureSampleParameter2D, -400, 0)
    sample.set_editor_property('parameter_name', 'DistortionMap')
    sample.set_editor_property('texture', unreal.load_asset(folder + '/T_SensorThermalRamp'))
    sample.set_editor_property('sampler_type', unreal.MaterialSamplerType.SAMPLERTYPE_LINEAR_COLOR)
    mask = library.create_material_expression(material, unreal.MaterialExpressionComponentMask, -150, 0)
    mask.set_editor_property('r', True)
    mask.set_editor_property('g', True)
    mask.set_editor_property('b', False)
    mask.set_editor_property('a', False)
    scene = library.create_material_expression(material, unreal.MaterialExpressionSceneTexture, 100, 0)
    scene.set_editor_property('scene_texture_id', unreal.SceneTextureId.PPI_POST_PROCESS_INPUT0)
    scene.set_editor_property('filtered', True)
    output = library.create_material_expression(material, unreal.MaterialExpressionCustom, 350, 0)
    output.set_editor_property('output_type', unreal.CustomMaterialOutputType.CMOT_FLOAT3)
    output.set_editor_property('inputs', inputs(('Color', 'UV', 'Size')))
    # Ogre's source-image sampler has a black border. UE clamps its scene
    # texture, so restore the partial black contribution at outer texel edges.
    output.set_editor_property('code', 'float2 a = saturate(UV.xy * Size.xy + 0.5); float2 b = saturate((1.0 - UV.xy) * Size.xy + 0.5); return Color.rgb * a.x * a.y * b.x * b.y;')
    for source, pin, target, name in (
            (screen, 'ViewportUV', uv, 'UV'), (crop, '', uv, 'Crop'),
            (uv, '', sample, 'UVs'), (sample, 'RGB', mask, ''),
            (mask, '', scene, 'UVs'), (scene, 'Color', output, 'Color'),
            (mask, '', output, 'UV'), (scene, 'Size', output, 'Size')):
        if not library.connect_material_expressions(source, pin, target, name):
            raise RuntimeError('Cannot connect Brown material input: ' + name)
    if not library.connect_material_property(output, '', unreal.MaterialProperty.MP_EMISSIVE_COLOR):
        raise RuntimeError('Cannot connect Brown distortion output')
    library.recompile_material(material)
    if not unreal.EditorAssetLibrary.save_loaded_asset(material):
        raise RuntimeError('Cannot save Brown distortion material')


def create_lidar_material(folder):
    material = unreal.AssetToolsHelpers.get_asset_tools().create_asset(
        'M_SensorLidarSurface', folder, unreal.Material, unreal.MaterialFactoryNew())
    material.set_editor_property('shading_model', unreal.MaterialShadingModel.MSM_UNLIT)
    material.set_editor_property('blend_mode', unreal.BlendMode.BLEND_MASKED)
    material.set_editor_property('opacity_mask_clip_value', 0.5)
    material.set_editor_property('used_with_skeletal_mesh', True)
    material.set_editor_property('used_with_instanced_static_meshes', True)
    library = unreal.MaterialEditingLibrary
    position = library.create_material_expression(material, unreal.MaterialExpressionWorldPosition, -700, 0)
    origin = library.create_material_expression(material, unreal.MaterialExpressionVectorParameter, -700, 150)
    origin.set_editor_property('parameter_name', 'SensorPositionCm')
    near = library.create_material_expression(material, unreal.MaterialExpressionScalarParameter, -700, 300)
    near.set_editor_property('parameter_name', 'NearCm')
    distance = library.create_material_expression(material, unreal.MaterialExpressionCustom, -400, 0)
    distance.set_editor_property('output_type', unreal.CustomMaterialOutputType.CMOT_FLOAT1)
    inputs = []
    for name in ('Position', 'Origin', 'Near'):
        item = unreal.CustomInput()
        item.set_editor_property('input_name', name)
        inputs.append(item)
    distance.set_editor_property('inputs', inputs)
    distance.set_editor_property('code', 'return length(Position.xyz - Origin.xyz) - Near;')
    interpolator = library.create_material_expression(material, unreal.MaterialExpressionVertexInterpolator, -100, 0)
    offset = library.create_material_expression(material, unreal.MaterialExpressionAdd, 100, 0)
    offset.set_editor_property('const_b', 0.5)
    retro = library.create_material_expression(material, unreal.MaterialExpressionVectorParameter, 100, 200)
    retro.set_editor_property('parameter_name', 'EncodedRetro')
    connections = ((position, '', distance, 'Position'), (origin, '', distance, 'Origin'),
                   (near, '', distance, 'Near'), (distance, '', interpolator, 'VS'),
                   (interpolator, '', offset, 'A'))
    for source, output, target, input_name in connections:
        if not library.connect_material_expressions(source, output, target, input_name):
            raise RuntimeError('Cannot connect LiDAR material input: ' + input_name)
    if not library.connect_material_property(offset, '', unreal.MaterialProperty.MP_OPACITY_MASK):
        raise RuntimeError('Cannot connect LiDAR spherical clipping')
    if not library.connect_material_property(retro, '', unreal.MaterialProperty.MP_EMISSIVE_COLOR):
        raise RuntimeError('Cannot connect LiDAR reflectivity')
    library.recompile_material(material)
    if not unreal.EditorAssetLibrary.save_loaded_asset(material):
        raise RuntimeError('Cannot save LiDAR material')


def create_thermal_resource(name, folder):
    if name == 'T_SensorThermalRamp':
        task = unreal.AssetImportTask()
        task.set_editor_property('filename', str(Path(unreal.Paths.project_plugins_dir()) / 'XoviumSensors/TestData/thermal-signature.png'))
        task.set_editor_property('destination_path', folder)
        task.set_editor_property('destination_name', name)
        task.set_editor_property('automated', True)
        unreal.AssetToolsHelpers.get_asset_tools().import_asset_tasks([task])
        texture = unreal.load_asset(folder + '/' + name)
        if texture is None:
            raise RuntimeError('Cannot import thermal ramp')
        texture.set_editor_property('srgb', False)
        texture.set_editor_property('compression_settings', unreal.TextureCompressionSettings.TC_VECTOR_DISPLACEMENTMAP)
        texture.set_editor_property('mip_gen_settings', unreal.TextureMipGenSettings.TMGS_NO_MIPMAPS)
        texture.set_editor_property('never_stream', True)
        texture.set_editor_property('filter', unreal.TextureFilter.TF_BILINEAR)
        if not unreal.EditorAssetLibrary.save_loaded_asset(texture):
            raise RuntimeError('Cannot save thermal ramp')
        return
    if name != 'M_SensorThermalSignature':
        raise RuntimeError('Unknown sensor material: ' + name)
    material = unreal.AssetToolsHelpers.get_asset_tools().create_asset(name, folder, unreal.Material, unreal.MaterialFactoryNew())
    material.set_editor_property('shading_model', unreal.MaterialShadingModel.MSM_UNLIT)
    sample = unreal.MaterialEditingLibrary.create_material_expression(material, unreal.MaterialExpressionTextureSampleParameter2D, -300, 0)
    sample.set_editor_property('parameter_name', 'HeatSignature')
    sample.set_editor_property('texture', unreal.load_asset(folder + '/T_SensorThermalRamp'))
    sample.set_editor_property('sampler_type', unreal.MaterialSamplerType.SAMPLERTYPE_LINEAR_COLOR)
    custom = unreal.MaterialEditingLibrary.create_material_expression(material, unreal.MaterialExpressionCustom, 0, 0)
    custom.set_editor_property('output_type', unreal.CustomMaterialOutputType.CMOT_FLOAT3)
    value = unreal.CustomInput()
    value.set_editor_property('input_name', 'Heat')
    custom.set_editor_property('inputs', [value])
    # UV0 red is physical data. Pack it before UE's half-float scene buffer;
    # ordinary exposure, lighting and display gamma are absent from this pass.
    # Integer masks avoid floating fmod/floor packing being optimized to black
    # by the UE 5.6 Vulkan material compiler. All 24 encoded bits survive RGBA16f.
    custom.set_editor_property('code', 'uint v = (uint)(saturate(float(Heat.r)) * 16777215.0f); return float3(v & 255u, (v >> 8u) & 255u, (v >> 16u) & 255u) / 255.0f;')
    if not unreal.MaterialEditingLibrary.connect_material_expressions(sample, 'RGB', custom, 'Heat'):
        raise RuntimeError('Cannot connect thermal texture')
    if not unreal.MaterialEditingLibrary.connect_material_property(custom, '', unreal.MaterialProperty.MP_EMISSIVE_COLOR):
        raise RuntimeError('Cannot connect thermal data output')
    unreal.MaterialEditingLibrary.recompile_material(material)
    if not unreal.EditorAssetLibrary.save_loaded_asset(material):
        raise RuntimeError('Cannot save thermal signature material')


def create_sensor_materials(names):
    folder = '/XoviumSensors'
    unreal.AssetRegistryHelpers.get_asset_registry().scan_paths_synchronous([folder], force_rescan=True)
    for name in names:
        if unreal.EditorAssetLibrary.does_asset_exist(folder + '/' + name):
            continue
        if name == 'M_SensorLidarSurface':
            create_lidar_material(folder)
            continue
        if name == 'M_SensorBrownDistortion':
            create_brown_material(folder)
            continue
        if name != 'M_SensorSegmentationStencil':
            create_thermal_resource(name, folder)
            continue
        material = unreal.AssetToolsHelpers.get_asset_tools().create_asset(
            name, folder, unreal.Material, unreal.MaterialFactoryNew())
        material.set_editor_property('material_domain', unreal.MaterialDomain.MD_POST_PROCESS)
        material.set_editor_property('blendable_location', unreal.BlendableLocation.BL_SCENE_COLOR_AFTER_TONEMAPPING)
        custom = unreal.MaterialEditingLibrary.create_material_expression(material, unreal.MaterialExpressionCustom, 0, 0)
        custom.set_editor_property('output_type', unreal.CustomMaterialOutputType.CMOT_FLOAT3)
        # Custom depth alone sees through unlabelled foreground geometry. Compare
        # against ordinary scene depth before returning the exact stencil byte.
        custom.set_editor_property('code',
            'float id = SceneDepth.r >= NearCm && SceneDepth.r < FarCm - 0.01 && CustomDepth.r <= SceneDepth.r + 0.01 ? Stencil.r / 255.0 : 0.0; return float3(id,id,id);')
        inputs = []
        for input_name in ('Stencil', 'CustomDepth', 'SceneDepth', 'NearCm', 'FarCm'):
            value = unreal.CustomInput()
            value.set_editor_property('input_name', input_name)
            inputs.append(value)
        custom.set_editor_property('inputs', inputs)
        for index, (input_name, kind) in enumerate((
                ('Stencil', unreal.SceneTextureId.PPI_CUSTOM_STENCIL),
                ('CustomDepth', unreal.SceneTextureId.PPI_CUSTOM_DEPTH),
                ('SceneDepth', unreal.SceneTextureId.PPI_SCENE_DEPTH))):
            node = unreal.MaterialEditingLibrary.create_material_expression(
                material, unreal.MaterialExpressionSceneTexture, -300, index * 150)
            node.set_editor_property('scene_texture_id', kind)
            if not unreal.MaterialEditingLibrary.connect_material_expressions(node, 'Color', custom, input_name):
                raise RuntimeError('Cannot connect stencil material input: ' + input_name)
        # UE binds a white dummy stencil when no custom-depth primitives are
        # visible. Scene-depth clipping excludes those background pixels.
        for index, (input_name, default) in enumerate((('NearCm', 0.0), ('FarCm', 1000000.0))):
            node = unreal.MaterialEditingLibrary.create_material_expression(
                material, unreal.MaterialExpressionScalarParameter, -600, index * 150)
            node.set_editor_property('parameter_name', input_name)
            node.set_editor_property('default_value', default)
            if not unreal.MaterialEditingLibrary.connect_material_expressions(node, '', custom, input_name):
                raise RuntimeError('Cannot connect stencil range parameter: ' + input_name)
        if not unreal.MaterialEditingLibrary.connect_material_property(custom, '', unreal.MaterialProperty.MP_EMISSIVE_COLOR):
            raise RuntimeError('Cannot connect stencil material output')
        unreal.MaterialEditingLibrary.recompile_material(material)
        if not unreal.EditorAssetLibrary.save_loaded_asset(material):
            raise RuntimeError('Cannot save ' + name)
