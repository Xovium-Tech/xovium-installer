"""Execute actual gz-common 7.4.0 CSV IO and gz-sim 10.5.0 EnvironmentPreload."""
import hashlib
import itertools
import json
import os
from pathlib import Path
import subprocess
from loaded_libraries import loaded_libraries
from xml.sax.saxutils import escape
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[2]
CACHE = ROOT / '.build/gazebo-reference'
PLUGIN = ROOT / 'backend/assets/unreal/Unreal/Plugins/XoviumSensors'
EXE = CACHE / 'runner/xovium-environmental-csv-reference'


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    scene = CACHE / 'environmental-csv-scenes'
    scene.mkdir(exist_ok=True)
    queries = [[t, *p, static] for t in (0, .004, .5, 1, 2, 2.000001)
               for p in ((0, 0, 0), (.25, .5, .75), (1, 1, 1), (3, 0, 0)) for static in (False, True)]
    rows = [[t, x, y, z, 20 + 2*x - 3*y + 4*z + 7*t, 100 + x*y + t*z]
            for t, x, y, z in itertools.product((0, 2), (0, 1), (0, 1), (0, 1))]
    def csv(header, records, quote=False):
        return ','.join(header) + '\n' + ''.join(','.join(('"'+str(v)+'"') if quote else str(v) for v in row) + '\n' for row in records)
    header = ['t', 'x', 'y', 'z', 'value', 'Temperature']
    normal = csv(header, rows)
    cases = []
    def case(name, text, native=True, run=True, columns=('t', 'x', 'y', 'z'), difference=''):
        cases.append(dict(name=name, csv=text, accept_native=native, run_dataframe=run,
                          columns=columns, queries=queries, difference=difference))
    case('simple_volume', normal)
    case('unordered_rows', csv(header, rows[::-1]))
    case('remapped_reordered_columns', csv(['timestamp', 'value', 'Z', 'X', 'Y', 'Temperature'], [[r[0], r[4], r[3], r[1], r[2], r[5]] for r in rows]), columns=('timestamp', 'X', 'Y', 'Z'))
    case('quoted_headers', csv(['"'+h+'"' for h in header], rows))
    case('quoted_numbers', csv(header, rows, True))
    for name, field in [('comma_header', '"humidity,air"'), ('quote_header', '"air""temperature"'), ('newline_header', '"air\ntemperature"'), ('unquoted_double_quote', 'air""temperature'), ('unicode_header', '温度')]:
        case(name, csv(header[:4]+[field, header[5]], rows))
    case('crlf_source_dialect', normal.replace('\n', '\r\n'), difference='Upstream Unix CSV retains CR in the last header; native preserves the same case-sensitive name.')
    case('whitespace_headers', csv(header[:4]+[' value ', 'Temperature'], rows))
    case('nonzero_start_time', csv(header, [[r[0]+10,*r[1:]] for r in rows]))
    case('duplicate_point_last_wins', csv(header, rows+[[0,0,0,0,999,888]]))
    case('case_sensitive_columns', csv(header[:4]+['value','Value'], rows))
    case('no_final_newline', normal.rstrip('\n'))
    case('scientific_numbers', csv(header, [[format(v, '+.9e') for v in r] for r in rows]))
    case('negative_values', csv(header, [[*r[:4],-r[4],-r[5]] for r in rows]))
    case('duplicate_headers', csv(header[:4]+['value','value'], rows), False, difference='Source overwrites a duplicated field; native rejects ambiguous headers atomically.')
    case('malformed_quote_after_valid_rows', normal+'"unfinished', False, difference='Source iterator silently stops at malformed row; native rejects the whole file.')
    case('short_row', normal+'0,0,0\n', False)
    case('extra_columns', normal+'0,0,0,0,1,2,999\n', False, difference='Source ignores extra row columns; native requires exact header width.')
    case('header_only', ','.join(header)+'\n', False, False, difference='No samples; source empty-grid session not queried.')
    case('empty_file', '', False)
    case('missing_time', normal.replace('t,x,y,z', 'time,x,y,z',1), False)
    case('missing_axis', normal.replace('t,x,y,z', 't,X,y,z',1), False)
    case('same_axis_twice', normal, False, columns=('t','x','x','z'))
    case('numeric_suffix', normal.replace('20,100', '20junk,100',1), False, difference='Source numeric extraction accepts a valid prefix; native requires a finite complete number.')
    case('invalid_number', normal.replace('20,100', 'nonsense,100',1), False, False, difference='Source IO<double> failure can return an unspecified value; it is deliberately not executed.')
    case('empty_number', normal.replace('20,100', ',100',1), False, False, difference='Source IO<double> failure can return an unspecified value; it is deliberately not executed.')
    case('blank_row', normal+'\n', False)
    case('whitespace_after_quote', normal+'0,0,0,0,"2" ,3\n', False, difference='Source iterator truncates; native rejects malformed quoted row.')
    case('no_value_columns', csv(header[:4], [r[:4] for r in rows]), False)
    (scene/'data.csv').write_text(normal)
    (scene/'replacement.csv').write_text(csv(header, [[*r[:4],r[4]+10,r[5]+10] for r in rows]))
    (scene/'remapped.csv').write_text(cases[2]['csv'])
    preloads=[]
    for name, options, file in [
        ('default_global','',str(scene/'data.csv')),
        ('relative_path','', 'data.csv'),
        ('static_global','<dimensions><ignore_time>true</ignore_time></dimensions>',str(scene/'data.csv')),
        ('spherical_degrees', '<dimensions><space reference="spherical" units="degrees"/></dimensions>',str(scene/'data.csv')),
        ('spherical_radians', '<dimensions><space reference="spherical" units="radians"/></dimensions>',str(scene/'data.csv')),
        ('ecef', '<dimensions><space reference="ecef"/></dimensions>',str(scene/'data.csv')),
        ('remapped', '<dimensions><time>timestamp</time><space reference="global"><x>X</x><y>Y</y><z>Z</z></space></dimensions>',str(scene/'remapped.csv')),
        ('invalid_reference', '<dimensions><space reference="unknown"/></dimensions>',str(scene/'data.csv')),
        ('missing_file','',str(scene/'missing.csv')),
        ('reload_valid','',str(scene/'data.csv'))]:
        xml=f'<sdf version="1.12"><world name="{name}"><plugin filename="gz-sim-environment-preload-system" name="gz::sim::systems::EnvironmentPreload"><data>{escape(file)}</data>{options}</plugin></world></sdf>'
        element=ET.fromstring(xml).find('world/plugin'); space=element.find('dimensions/space')
        requested=dict(columns=[element.findtext('dimensions/time','t')]+[(space.findtext(axis,axis) if space is not None else axis) for axis in ('x','y','z')],
                       spatial_reference=space.get('reference','global') if space is not None else 'global',
                       angular_units=space.get('units','radians') if space is not None else 'radians',
                       static_time=element.findtext('dimensions/ignore_time','false')=='true')
        path=Path(file);path=path if path.is_absolute() else scene/path
        entry=dict(name=name,sdf=xml,world_path=str(scene/'world.sdf'),queries=queries,requested=requested)
        if path.is_file():entry['csv']=path.read_text()
        if name=='reload_valid':
            entry['reload_path']=str(scene/'replacement.csv');entry['reload_csv']=(scene/'replacement.csv').read_text()
        preloads.append(entry)
    inp=CACHE/'environmental-csv-input.json';inp.write_text(json.dumps(dict(csv=cases,preloads=preloads)))
    raw=CACHE/'environmental-csv-reference-raw.json'
    result=subprocess.run([str(EXE),str(inp),str(raw)],capture_output=True,text=True,env={**os.environ,'LD_DEBUG':'files','GZ_PARTITION':'xovium-environmental-csv-reference'},check=True)
    (CACHE/'environmental-csv-reference.log').write_text(result.stdout+result.stderr)
    data=json.loads(raw.read_text());assert len(data['csv'])==33 and len(data['preloads'])==10
    source_files=['gz-common/io/src/CSVStreams.cc','gz-common/io/include/gz/common/CSVStreams.hh','gz-common/io/include/gz/common/DataFrame.hh','gz-common/io/include/gz/common/IOBase.hh','gz-sim/src/systems/environment_preload/EnvironmentPreload.cc']
    for name in ('CSVStreams.hh','DataFrame.hh','IOBase.hh'):
        assert (CACHE/'gz-common/io/include/gz/common'/name).read_bytes()==(Path('/usr/include/gz/common7/gz/common')/name).read_bytes()
    producer=ROOT/'tests/gazebo/environmental_csv_reference.cpp'
    libraries={str(p):digest(p) for p in [Path('/usr/lib/x86_64-linux-gnu/libgz-common-io.so.7.4.0')]}
    libraries.update(loaded_libraries(result.stderr,'libgz-sim-environment-preload-system.so','10.5.0'))
    data['provenance']=dict(producer=str(producer.relative_to(ROOT)),producer_sha256=digest(producer),executable_sha256=digest(EXE),source_sha256={s:digest(CACHE/s) for s in source_files},libraries=libraries,library_resolution="Actual ld.so init path for EnvironmentPreload; linked gz-common IO version and headers verified separately.",source_lock='Documentation/gazebo-source-lock.json',scope='Actual CSV parser/DataFrame and loaded EnvironmentPreload; undefined numeric inputs are tokenized but not evaluated. No Unreal expected-value code.')
    output=PLUGIN/'TestData/gazebo-environmental-csv-reference.json';output.write_text(json.dumps(data,indent=2,ensure_ascii=False)+'\n')
    print(f'Generated {len(cases)} CSV cases and {len(preloads)} actual preload cases: {output}')

if __name__=='__main__':main()
