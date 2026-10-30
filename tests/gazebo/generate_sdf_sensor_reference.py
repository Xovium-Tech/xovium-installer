"""Capture actual pinned SDFormat defaults, aliases, coercions and diagnostics.

The serialized typed DOM is reference evidence, not a handwritten expected-value
model. Every case runs in a separate process so malformed source input cannot
corrupt other observations. This does not claim Unreal import is implemented.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
from loaded_libraries import loaded_libraries

ROOT = Path(__file__).resolve().parents[2]
CACHE = ROOT / '.build/gazebo-reference'
EXECUTABLE = CACHE / 'runner/xovium-sdf-sensor-reference'


def scenarios():
    cases = []
    def add(name, kind='imu', body='', attributes='', sensor_name='sensor-id', xml=None):
        fragment = xml if xml is not None else f'<sensor name="{sensor_name}" type="{kind}" {attributes}>{body}</sensor>'
        cases.append(dict(name=name, fragment=fragment))
    for kind in ('imu','navsat','gps','magnetometer','altimeter','air_pressure','air_speed',
                 'force_torque','contact','camera','depth_camera','depth','rgbd_camera','rgbd',
                 'segmentation_camera','segmentation','boundingbox_camera','boundingbox',
                 'thermal_camera','thermal','wide_angle_camera','gpu_lidar','gpu_ray','lidar','ray','logical_camera'):
        add('default_'+kind,kind)
    add('common_metadata',body='<always_on>false</always_on><update_rate>500</update_rate><topic>/robot/imu</topic><frame_id>frame &amp; id</frame_id><enable_metrics>true</enable_metrics><visualize>true</visualize>')
    add('pose_radians',body='<pose>1 -2 3 .2 -.3 .4</pose>')
    add('pose_degrees',body='<pose degrees="true">1 -2 3 30 -45 90</pose>')
    add('pose_quaternion',body='<pose rotation_format="quat_xyzw">1 2 3 .1 .2 .3 .9</pose>')
    add('pose_unit_quaternion',body='<pose rotation_format="quat_xyzw">1 2 3 .5 .5 .5 .5</pose>')
    add('pose_quaternion_zero',body='<pose rotation_format="quat_xyzw">1 2 3 0 0 0 0</pose>')
    add('pose_quaternion_degrees',body='<pose rotation_format="quat_xyzw" degrees="true">1 2 3 0 0 0 1</pose>')
    add('pose_relative_to',body='<pose relative_to="reference">1 2 3 0 0 0</pose>')
    add('pose_unknown_format',body='<pose rotation_format="unknown">1 2 3 0 0 0</pose>')
    add('pose_missing_value',body='<pose>1 2 3 4 5</pose>')
    add('pose_extra_value',body='<pose>1 2 3 4 5 6 7</pose>')
    add('pose_nonfinite',body='<pose>nan 0 0 0 0 0</pose>')
    for rate in ('0','0.01','30','250','500','1000','1001','-1','nan','inf','4garbage','1e-999'):
        add('rate_'+rate.replace('.','_'),body=f'<update_rate>{rate}</update_rate>')
    for value in ('true','false','1','0','yes','TRUE',''):
        add('always_on_'+(value or 'empty'),body=f'<always_on>{value}</always_on>')
    noise='<noise type="gaussian_quantized"><mean>.2</mean><stddev>.01</stddev><bias_mean>.3</bias_mean><bias_stddev>.02</bias_stddev><dynamic_bias_stddev>.001</dynamic_bias_stddev><dynamic_bias_correlation_time>5</dynamic_bias_correlation_time><precision>.001</precision></noise>'
    add('imu_noise_and_reference',body=f'<imu><angular_velocity><x>{noise}</x></angular_velocity><linear_acceleration><z>{noise}</z></linear_acceleration><enable_orientation>false</enable_orientation><orientation_reference_frame><localization>NED</localization></orientation_reference_frame></imu>')
    add('imu_custom_reference',body='<imu><orientation_reference_frame><localization>CUSTOM</localization><custom_rpy parent_frame="world">.1 -.2 .3</custom_rpy></orientation_reference_frame></imu>')
    add('imu_gravity_reference',body='<imu><orientation_reference_frame><localization>GRAV_UP</localization><grav_dir_x parent_frame="world">1 0 0</grav_dir_x></orientation_reference_frame></imu>')
    add('navsat_noise','navsat',f'<navsat><position_sensing><horizontal>{noise}</horizontal><vertical>{noise}</vertical></position_sensing><velocity_sensing><horizontal>{noise}</horizontal><vertical>{noise}</vertical></velocity_sensing></navsat>')
    add('magnetometer_noise','magnetometer',f'<magnetometer><x>{noise}</x><y>{noise}</y><z>{noise}</z></magnetometer>')
    add('pressure_reference_noise','air_pressure',f'<air_pressure><reference_altitude>123.5</reference_altitude><pressure>{noise}</pressure></air_pressure>')
    add('airspeed_noise','air_speed',f'<air_speed><pressure>{noise}</pressure></air_speed>')
    add('altimeter_noise','altimeter',f'<altimeter><vertical_position>{noise}</vertical_position><vertical_velocity>{noise}</vertical_velocity></altimeter>')
    add('force_torque_frame_noise','force_torque',f'<force_torque><frame>parent</frame><measure_direction>child_to_parent</measure_direction><force><x>{noise}</x></force><torque><z>{noise}</z></torque></force_torque>')
    add('noise_negative_stddev',body='<imu><angular_velocity><x><noise type="gaussian"><stddev>-.1</stddev></noise></x></angular_velocity></imu>')
    add('noise_unknown_type',body='<imu><angular_velocity><x><noise type="uniform"><stddev>.1</stddev></noise></x></angular_velocity></imu>')
    add('contact_collision','contact','<contact><collision>body::collision</collision><topic>/contacts</topic></contact>')
    add('lidar_scan_noise','gpu_lidar',f'<lidar><scan><horizontal><samples>31</samples><resolution>2</resolution><min_angle>-.5</min_angle><max_angle>.8</max_angle></horizontal><vertical><samples>3</samples><resolution>1</resolution><min_angle>-.1</min_angle><max_angle>.2</max_angle></vertical></scan><range><min>.2</min><max>80</max><resolution>.01</resolution></range>{noise}</lidar>')
    add('lidar_invalid_samples','lidar','<lidar><scan><horizontal><samples>0</samples></horizontal></scan></lidar>')
    add('logical_camera_limits','logical_camera','<logical_camera><near>.25</near><far>75</far><horizontal_fov>1.2</horizontal_fov><aspect_ratio>1.7</aspect_ratio></logical_camera>')
    camera='<horizontal_fov>1.2</horizontal_fov><image><width>64</width><height>48</height><format>R8G8B8</format></image><clip><near>.2</near><far>50</far></clip>'
    add('camera_trigger_intrinsics','camera','<camera>'+camera+'<triggered>true</triggered><trigger_topic>/trigger</trigger_topic><camera_info_topic>/calibration</camera_info_topic><optical_frame_id>optical</optical_frame_id><lens><intrinsics><fx>52</fx><fy>51</fy><cx>31</cx><cy>23</cy><s>0.5</s></intrinsics></lens><noise><type>gaussian</type><mean>.01</mean><stddev>.02</stddev></noise></camera>')
    add('camera_distortion','camera','<camera>'+camera+'<distortion><k1>.1</k1><k2>-.02</k2><k3>.003</k3><p1>.001</p1><p2>-.002</p2><center>.45 .55</center></distortion></camera>')
    add('rgbd_depth_limits','rgbd_camera','<camera>'+camera+'<depth_camera><clip><near>.3</near><far>20</far></clip></depth_camera></camera>')
    add('segmentation_instance','segmentation_camera','<camera>'+camera+'<segmentation_type>panoptic</segmentation_type></camera>')
    add('boundingbox_3d','boundingbox_camera','<camera>'+camera+'<box_type>3d</box_type></camera>')
    add('thermal_format','thermal_camera','<camera>'+camera.replace('R8G8B8','L16')+'</camera>')
    add('wide_lens','wide_angle_camera','<camera>'+camera+'<lens><type>custom</type><scale_to_hfov>false</scale_to_hfov><cutoff_angle>2.3</cutoff_angle><env_texture_size>128</env_texture_size><custom_function><c1>1.1</c1><c2>1.2</c2><c3>.1</c3><f>.8</f><fun>sin</fun></custom_function></lens></camera>')
    add('unknown_kind','unknown_sensor')
    add('unknown_attribute',attributes='mystery="1"')
    add('unknown_element',body='<mystery>1</mystery>')
    add('duplicate_rate',body='<update_rate>20</update_rate><update_rate>50</update_rate>')
    add('duplicate_attribute',xml='<sensor name="one" name="two" type="imu"/>')
    add('missing_name',xml='<sensor type="imu"/>')
    add('empty_name',sensor_name='')
    add('reserved_name',sensor_name='__model__')
    add('missing_type',xml='<sensor name="one"/>')
    add('malformed_xml',xml='<sensor name="one" type="imu"><imu></sensor>')
    add('plugin_extension',body='<plugin filename="unknown.so" name="unknown"><value>1</value></plugin>')
    add('custom_environment','custom','<gz:environmental_sensor><environment_variable>temperature</environment_variable></gz:environmental_sensor>',attributes='gz:type="environmental_sensor"')
    beams=''.join(f'<beam id="{i+1}"><aperture>2</aperture><rotation>{45+90*i}</rotation><tilt>30</tilt></beam>' for i in range(4))
    add('custom_dvl','custom','<gz:dvl><type>piston</type><arrangement degrees="true">'+beams+'</arrangement><minimum_range>.1</minimum_range><maximum_range>100</maximum_range><resolution>.01</resolution><tracking><bottom_mode><when>always</when></bottom_mode><water_mass_mode><when>always</when><water_velocity><x>u</x><y>v</y><z>w</z></water_velocity><boundaries><near>20</near><far>60</far></boundaries><bins>5</bins></water_mass_mode></tracking></gz:dvl>',attributes='gz:type="dvl"')
    for kind in ('sonar','rfid','rfidtag','wireless_receiver','wireless_transmitter','multicamera'):
        add('legacy_schema_'+kind,kind)
    add('xml_entity_text',body='<frame_id>a &amp; b &lt; c &#x41;</frame_id>')
    add('xml_unknown_entity',body='<frame_id>&unknown;</frame_id>')
    add('xml_bare_ampersand',body='<frame_id>a & b</frame_id>')
    add('xml_cdata',body='<frame_id><![CDATA[a < b]]></frame_id>')
    add('xml_custom_pi',xml='<?custom value?><sensor name="one" type="imu"/>')
    add('multiple_sensors',xml='<sensor name="one" type="imu"/><sensor name="two" type="air_pressure"/>')
    add('duplicate_sensor_names',xml='<sensor name="one" type="imu"/><sensor name="one" type="air_pressure"/>')
    return cases


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--output',type=Path,default=CACHE/'sdf-sensor-reference.json')
    parser.add_argument('--evidence-dir',type=Path,default=CACHE/'sdf-sensor-cases')
    parser.add_argument('--cases',nargs='+')
    args=parser.parse_args();out=args.evidence_dir.resolve();out.mkdir(parents=True,exist_ok=True)
    digest=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
    selected=[c for c in scenarios() if not args.cases or c['name'] in args.cases]
    results=[];libraries={}
    for c in selected:
        p=out/(c['name']+'.sdf')
        p.write_text('<sdf version="1.12"><model name="model"><link name="link">'+c['fragment']+'</link></model></sdf>\n')
        run=subprocess.run([str(EXECUTABLE),str(p)],text=True,capture_output=True,env={**os.environ,'LD_DEBUG':'files'},timeout=30)
        log=out/(c['name']+'.log');log.write_text(run.stderr)
        raw=out/(c['name']+'.json');raw.write_text(run.stdout)
        if run.returncode:raise RuntimeError(f'Parser process failed for {c["name"]}: {run.returncode}; see {log}')
        data=json.loads(run.stdout);assert data['sdformat_version']=='16.1.0',data['sdformat_version']
        libraries.update(loaded_libraries(run.stderr,'libsdformat','16.1.0'))
        libraries.update(loaded_libraries(run.stderr,'libtinyxml2','10.0.0'))
        results.append({**c,**data,'capture':{'input':str(p.relative_to(ROOT)),'input_sha256':digest(p),'log':str(log.relative_to(ROOT)),'log_sha256':digest(log),'raw_output':str(raw.relative_to(ROOT)),'raw_sha256':digest(raw)}})
    source=CACHE/'sdformat'
    files=[*sorted((source/'sdf/1.12').glob('*.sdf')),*sorted((source/'src').glob('*.cc')),source/'LICENSE']
    producer=Path(__file__).with_name('sdf_sensor_reference.cpp')
    data={'sdformat_version':'16.1.0','sdf_version':'1.12','scenarios':results,'provenance':{'producer':str(producer.relative_to(ROOT)),'producer_sha256':digest(producer),'generator_sha256':digest(Path(__file__)),'executable_sha256':digest(EXECUTABLE),'loaded_libraries':libraries,'source_lock':'Documentation/gazebo-source-lock.json','source_sha256':{str(p.relative_to(source)):digest(p) for p in files},'scope':'Actual readStringWithoutConversion and Sensor::Load/ToElement. Records acceptance/defaults/diagnostics, including unsupported or unsafe values. Does not imply successful sensor runtime creation or native import support.'}}
    args.output.write_text(json.dumps(data,indent=2,allow_nan=False)+'\n')
    print(json.dumps({'cases':len(results),'parsed':sum(c['parsed'] for c in results),'sensors':sum(len(c['sensors']) for c in results),'output':str(args.output)}))


if __name__=='__main__':main()
