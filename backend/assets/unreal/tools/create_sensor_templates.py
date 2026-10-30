"""Create missing sensor Blueprint/definition assets in UE 5.6.1 after building.

Run with -run=pythonscript -script=... . Existing edited assets are preserved.
The runtime does not require Python. The manifest also drives artifact checks.
"""
import json
import runpy
import re
from pathlib import Path
import unreal

folder = '/XoviumSensors'
# Commandlets can start before the asset registry has discovered existing assets.
unreal.AssetRegistryHelpers.get_asset_registry().scan_paths_synchronous([folder], force_rescan=True)
resources = json.loads(Path(__file__).with_name('sensor_render_resources.json').read_text())
runpy.run_path(str(Path(__file__).with_name('create_sensor_materials.py')))['create_sensor_materials'](resources)
assets = unreal.AssetToolsHelpers.get_asset_tools()
for item in json.loads(Path(__file__).with_name('sensor_templates.json').read_text()):
    for entry in item.get('datasets', []):
        dataset_name = entry['asset']
        if not unreal.EditorAssetLibrary.does_asset_exist(folder + '/' + dataset_name):
            source = Path(unreal.Paths.project_plugins_dir()) / 'XoviumSensors' / entry['source']
            data = json.loads(source.read_text())
            reference = unreal.EnvironmentalFieldReference()
            enum_name = re.sub(r'(?<!^)(?=[A-Z])', '_', data['reference']['coordinates']).upper()
            reference.set_editor_property('coordinates', getattr(unreal.EnvironmentalCoordinates, enum_name))
            reference.set_editor_property('gazebo_heading_rad', data['reference'].get('gazeboHeadingRad', 0))
            variables = []
            for column in data['variables']:
                points = []
                for time, x, y, z, value in column['points']:
                    points.append(unreal.SensorScalarFieldPoint(time_seconds=time, coordinates=unreal.Vector(x, y, z), value=value))
                field = unreal.SensorScalarField(points=points)
                variables.append(unreal.EnvironmentalVariable(name=column['name'], units=column.get('units', ''), field=field))
            dataset = unreal.SensorEnvironmentalDataset(reference=reference, static_time=data.get('staticTime', False), variables=variables)
            factory = unreal.DataAssetFactory()
            factory.set_editor_property('data_asset_class', unreal.EnvironmentalDatasetAsset)
            asset = assets.create_asset(dataset_name, folder, unreal.EnvironmentalDatasetAsset, factory)
            if asset is None:
                raise RuntimeError('Cannot create ' + dataset_name)
            asset.set_editor_property('dataset', dataset)
            if not unreal.EditorAssetLibrary.save_loaded_asset(asset):
                raise RuntimeError('Cannot save ' + dataset_name)
    name = item['blueprint']
    blueprint = unreal.load_asset(folder + '/' + name) if unreal.EditorAssetLibrary.does_asset_exist(folder + '/' + name) else None
    if blueprint is None:
        factory = unreal.BlueprintFactory()
        factory.set_editor_property('parent_class', getattr(unreal, item['parent']))
        blueprint = assets.create_asset(name, folder, unreal.Blueprint, factory)
        if blueprint is None:
            raise RuntimeError('Cannot create ' + name)
        unreal.BlueprintEditorLibrary.compile_blueprint(blueprint)
        if not unreal.EditorAssetLibrary.save_loaded_asset(blueprint):
            raise RuntimeError('Cannot save ' + name)
    sensor_class = unreal.load_class(None, folder + '/' + name + '.' + name + '_C')
    if sensor_class is None:
        raise RuntimeError(name + ' does not have a compiled class')
    name = item['definition']
    definition = unreal.load_asset(folder + '/' + name) if unreal.EditorAssetLibrary.does_asset_exist(folder + '/' + name) else None
    if definition is None:
        factory = unreal.DataAssetFactory()
        factory.set_editor_property('data_asset_class', unreal.SensorDefinition)
        definition = assets.create_asset(name, folder, unreal.SensorDefinition, factory)
        if definition is None:
            raise RuntimeError('Cannot create ' + name)
        kind = getattr(unreal.SimSensorKind, item['kind'])
        defaults = unreal.SensorManagerComponent.default_configuration(kind)
        definition.set_editor_property('sensor_class', sensor_class)
        definition.set_editor_property('defaults', defaults)
        definition.set_editor_property('display_name', defaults.get_editor_property('sensor_name'))
        definition.set_editor_property('measurement_type', defaults.get_editor_property('sensor_name'))
        definition.set_editor_property('description', 'Managed ' + defaults.get_editor_property('sensor_name') + '; see Gazebo compatibility coverage.')
        if not unreal.EditorAssetLibrary.save_loaded_asset(definition):
            raise RuntimeError('Cannot save ' + name)
unreal.log('XOVIUM_SENSOR_TEMPLATES_READY')
