"""Build the lit runtime material independently of the editor survey and terrain."""
import hashlib
from pathlib import Path


def asset_name():
    script = Path(__file__).resolve()
    key = hashlib.sha256(script.read_bytes() + script.with_name('architecture.ush').read_bytes())
    return 'M_Buildings_' + key.hexdigest()[:16]


def ground_name():
    return asset_name().replace('M_Buildings_', 'M_Ground_')


def distant_name():
    return asset_name().replace('M_Buildings_', 'M_Distant_')


def terrain_shader():
    # One shared sampler, one lookup per pixel. Compute derivatives before
    # branching so that imagery on opposite sides of a cell joins seamlessly.
    code = """
        float2 ne = PositionNE / 40000.;
        float2 cell = floor(ne+.5);
        float2 delta = cell-CentreMask.xy;
        float2 uv = float2(ne.y-cell.y,cell.x-ne.x)*.78125+.5;
        float2 projected = float2(ne.y,-ne.x)*.78125;
        float2 dx = ddx(projected), dy = ddy(projected);
        if (CentreMask.z < .5 || any(abs(delta)>2.)) return Ground;
        int tile = (int(delta.x)+2)*5+int(delta.y)+2;
        float4 texel = float4(0.,0.,0.,0.);
    """
    for i in range(25):
        code += (f'[branch] if (tile == {i}) texel = '
                 f'Texture2DSampleGrad(Ortho{i}, Ortho0Sampler, uv, dx, dy);\n')
    return code + """
        float2 edge = abs(ne-CentreMask.xy);
        float fade = 1.-smoothstep(2.1,2.5,max(edge.x,edge.y));
        return lerp(Ground,texel.rgb,fade*texel.a);
    """


def build(terrain=False, distant=False):
    import unreal
    name = distant_name() if distant else ground_name() if terrain else asset_name()
    folder = '/Game/OpenScene/Materials'
    if unreal.EditorAssetLibrary.does_asset_exist(folder + '/' + name):
        return
    mat = unreal.AssetToolsHelpers.get_asset_tools().create_asset(
        name, folder, unreal.Material, unreal.MaterialFactoryNew())
    edit = unreal.MaterialEditingLibrary

    def node(cls, x, y):
        return edit.create_material_expression(mat, cls, x, y)

    def wire(src, pin, dest, inp):
        if not edit.connect_material_expressions(src, pin, dest, inp):
            raise RuntimeError(f'Cannot connect {src.get_name()} {pin} to {dest.get_name()} {inp}')

    def output(src, prop):
        if not edit.connect_material_property(src, '', prop):
            raise RuntimeError(f'Cannot connect building material output {prop}')

    white = unreal.load_asset('/Engine/EngineResources/WhiteSquareTexture')
    if distant:
        # A single unlit draw. Vertex alpha selects wall, crown or roof.
        # Filter out subpixel patterns before they can sparkle during flight.
        mat.set_editor_property('shading_model', unreal.MaterialShadingModel.MSM_UNLIT)
        colour = node(unreal.MaterialExpressionVertexColor, -1000, 0)
        args = {'Tint': (colour, ''), 'Kind': (colour, 'A'),
                'Pos': (node(unreal.MaterialExpressionWorldPosition, -1000, 300), 'XYZ')}
        code = """
            float3 p = Pos*.01;
            float footprint = max(length(ddx(p)), length(ddy(p)));
            float variation = 1.-smoothstep(.65, 3.2, footprint);
            float3 cell = floor(p*.72);
            float noise = frac(52.982 * frac(dot(cell,float3(.06711,.005837,.09731))))-.5;
            if (Kind > .75) return Tint * (.26 + .07*noise*variation);
            if (Kind > .25) return Tint * (.49 + .45*noise*variation);
            float2 uv = frac(float2(p.x+p.y, p.z)/3.2);
            float2 pane = smoothstep(.16, .35, abs(uv-.5));
            float glass = (1.-pane.x)*(1.-pane.y);
            return Tint * (.21 + (.036-.15*glass)*variation);
        """
    elif terrain:
        position = node(unreal.MaterialExpressionWorldPosition, -1000, -720)
        coarse = node(unreal.MaterialExpressionTextureSampleParameter2D, -1000, -480)
        coarse.set_editor_property('parameter_name', 'TerrainTexture')
        coarse.set_editor_property('texture', white)
        centre = node(unreal.MaterialExpressionVectorParameter, -1000, -200)
        centre.set_editor_property('parameter_name', 'CentreMask')
        centre.set_editor_property('default_value', unreal.LinearColor(0, 0, 0, 0))
        args = {'PositionNE': (position, 'XY'), 'Ground': (coarse, 'RGB'),
                'CentreMask': (centre, '')}
        for i in range(25):
            tile = node(unreal.MaterialExpressionTextureObjectParameter, -1000, i*245)
            tile.set_editor_property('parameter_name', f'Ortho{i}')
            tile.set_editor_property('texture', white)
            args[f'Ortho{i}'] = (tile, '')
        code = terrain_shader()
    else:
        def coord(channel):
            uv = node(unreal.MaterialExpressionTextureCoordinate, -1400, channel*180)
            uv.set_editor_property('coordinate_index', channel)
            return uv

        # UV0 maps each 512 m swatch. On an untextured road the runtime
        # projects that swatch into an already loaded Dynamic Terrain page.
        transform = node(unreal.MaterialExpressionVectorParameter, -1720, -460)
        transform.set_editor_property('parameter_name', 'PhotoTransform')
        transform.set_editor_property('default_value', unreal.LinearColor(1.,1.,0.,0.))
        uv0 = node(unreal.MaterialExpressionCustom, -1240, -460)
        uv0.set_editor_property('output_type', unreal.CustomMaterialOutputType.CMOT_FLOAT2)
        uv0.set_editor_property('code', 'return UV * Mapping.xy + float2(Mapping.z, OffsetY);')
        transform_pins = []
        for key in ('UV', 'Mapping', 'OffsetY'):
            pin = unreal.CustomInput()
            pin.set_editor_property('input_name', key)
            transform_pins.append(pin)
        uv0.set_editor_property('inputs', transform_pins)
        wire(coord(0), '', uv0, 'UV')
        wire(transform, '', uv0, 'Mapping')
        wire(transform, 'A', uv0, 'OffsetY')
        photo = node(unreal.MaterialExpressionTextureSampleParameter2D, -1020, -420)
        photo.set_editor_property('parameter_name', 'RoofPhoto')
        photo.set_editor_property('texture', white)
        wire(uv0, '', photo, 'UVs')
        active = node(unreal.MaterialExpressionScalarParameter, -1000, -660)
        active.set_editor_property('parameter_name', 'UseRoofPhoto')
        active.set_editor_property('default_value', 0.)
        args = {
            'PhotoUV': (uv0, ''), 'Detail': (coord(1), ''), 'Extent': (coord(2), ''),
            'Variant': (coord(3), ''), 'Tint': (node(unreal.MaterialExpressionVertexColor, -1000, 330), ''),
            'ViewDir': (node(unreal.MaterialExpressionCameraVectorWS, -1000, 650), ''),
            'PhotoRGB': (photo, 'RGB'), 'Coverage': (photo, 'A'), 'HavePhoto': (active, '')
        }
        code = Path(__file__).with_name('architecture.ush').read_text()
    shader = node(unreal.MaterialExpressionCustom, -620, 0)
    shader.set_editor_property('description', 'Distant' if distant else 'Neighbourhood' if terrain else 'Overture walls and roofs')
    types = unreal.CustomMaterialOutputType
    shader.set_editor_property('output_type', types.CMOT_FLOAT3 if terrain or distant else types.CMOT_FLOAT4)
    shader.set_editor_property('code', code)
    inputs = []
    for key in args:
        pin = unreal.CustomInput()
        pin.set_editor_property('input_name', key)
        inputs.append(pin)
    shader.set_editor_property('inputs', inputs)
    for key, (src, channel) in args.items():
        wire(src, channel, shader, key)
    if distant:
        output(shader, unreal.MaterialProperty.MP_EMISSIVE_COLOR)
    elif terrain:
        output(shader, unreal.MaterialProperty.MP_BASE_COLOR)
        rough = node(unreal.MaterialExpressionConstant, -150, 300)
        rough.set_editor_property('r', .95)
        output(rough, unreal.MaterialProperty.MP_ROUGHNESS)
    else:
        for i, prop in enumerate((unreal.MaterialProperty.MP_BASE_COLOR, unreal.MaterialProperty.MP_ROUGHNESS)):
            mask = node(unreal.MaterialExpressionComponentMask, -220, i*200)
            for channel in 'rgba':
                mask.set_editor_property(channel, (channel == 'a') == bool(i))
            wire(shader, '', mask, '')
            output(mask, prop)
            if i == 0:
                # Approximate diffuse sky bounce on shaded walls in the simulator's
                # daylight setup. Leave sunlit aerial photos at the terrain exposure.
                bounce = node(unreal.MaterialExpressionCustom, 50, 450)
                bounce.set_editor_property('description', 'Daylight fill on facades')
                bounce.set_editor_property('output_type', unreal.CustomMaterialOutputType.CMOT_FLOAT3)
                bounce.set_editor_property('code', 'return SurfaceRGB * (Extent.y > 0. ? .15 : 0.);')
                pins = []
                for key in ('SurfaceRGB', 'Extent'):
                    pin = unreal.CustomInput()
                    pin.set_editor_property('input_name', key)
                    pins.append(pin)
                bounce.set_editor_property('inputs', pins)
                wire(mask, '', bounce, 'SurfaceRGB')
                wire(args['Extent'][0], '', bounce, 'Extent')
                output(bounce, unreal.MaterialProperty.MP_EMISSIVE_COLOR)
    edit.recompile_material(mat)
    if not unreal.EditorAssetLibrary.save_loaded_asset(mat, only_if_is_dirty=False):
        raise RuntimeError('Cannot save ' + name)
    unreal.log('OPEN_SCENE saved ' + name)


if __name__ == '__main__':
    import sys
    if '--asset-name' in sys.argv:
        print(asset_name())
    else:
        build()
        build(terrain=True)
        build(distant=True)
