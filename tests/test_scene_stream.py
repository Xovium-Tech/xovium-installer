"""Offline checks for the live worker. Run with the open scene virtualenv."""
from pathlib import Path
import json
import os
import sys
import tempfile
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'backend/assets/open_scene'))
import stream
try:
    import stream_tiles as tiles
    import lod_tiles as lod
    import roof_tiles as roofs
    import roads
    import satellite as sat
    import numpy as np
except ModuleNotFoundError as e:
    if e.name in ('stream_tiles', 'cloud', 'terrain', 'export', 'lod_tiles', 'roads', 'satellite'):
        raise
    tiles = None


@unittest.skipIf(tiles is None, 'Requires backend/assets/open_scene/requirements.txt')
class FlightCells(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.directory = Path(temp.name)
        self.cache = self.directory / 'tiles'
        self.cache.mkdir()
        scene = dict(origin={'latitude': 47.39, 'longitude': 8.53}, zoom=14,
                     cells_per_tile=32, raw_terrain_origin_m=420, overture_release='test', solids=0)
        (self.directory / 'scene.json').write_text(json.dumps(scene))
        self.source = tiles.Source(self.directory, self.cache)

    class Flat:
        def height(self,e,n):
            return 3.

    def test_worldwide_raster_addresses_and_cover_fallback(self):
        self.assertEqual(sat.quadkey(*sat.address(48.1372,11.5756)), '1202300022')
        self.assertIn('S03W003',sat.esa_url(-.1,-.1,False))
        self.assertEqual(len(sat.urls((-.005,-.002,.005,.002),'chm')),4)
        cover = np.array([[[10,20],[20,80]]])
        image = np.full((4,2,2),500.,np.float32)
        image[1,1,1] = 1250
        valid = np.ones((2,2),bool)
        with patch.object(sat,'read_grid',side_effect=[OSError('no height'),(cover,valid),(image,valid)]):
            h,rgb,errors = sat.plants((),2,True)
        self.assertGreater(h[0,0],5.)
        self.assertTrue(1. < h[0,1] < 2.8)
        self.assertEqual(h[1,1],0.)
        self.assertFalse(np.array_equal(rgb[0,0],rgb[1,1]))
        self.assertTrue(errors)
        # A known zero height is bare ground even in a coarse forest pixel.
        with patch.object(sat,'read_grid',side_effect=[(np.zeros((1,2,2)),valid),(cover,valid),(image,valid)]):
            self.assertEqual(sat.plants((),2,True)[0][0,0],0.)

    def test_satellite_ground_colour_masks_and_budget(self):
        h = np.zeros((200,200),np.float32)
        h[99,100],h[140,85],h[120,90] = 12.,2.,8.
        rgb = np.full((200,200,3),(120,135,90),np.uint8)
        sat.exclude(h,(0,0),[sat.shapely.box(-22.,-44.,-16.,-38.)])
        self.assertEqual(h[120,90],0.)
        def samples(budget):
            return sat.generate((0,0),self.Flat(),h,rgb,h>0,budget)
        first = samples(100)
        self.assertEqual(len(first),12)
        np.testing.assert_array_equal(first,samples(100))
        self.assertEqual(len(samples(10)),6)
        self.assertEqual(set(first['cls']),{2,131,133})
        self.assertTrue((first['rgb']==[120,135,90]).all())
        self.assertEqual(first['pos'][:,2].max(),15.)
        self.assertTrue((first['pos'][first['cls']==2,2]==3.).all())

    def test_partial_survey_and_private_foliage_channel(self):
        f = sat.Foliage(self.directory,self.cache)
        f.measured = True
        data = np.zeros(3,dtype=tiles.POINT)
        data['cls'] = [2,5,6]
        tiles.publish(self.cache,(0,0),data,True,dict(measured=True,missing=[]))
        survey = self.cache/'0_0.points'
        original = survey.read_bytes()
        with patch.object(sat,'plants',side_effect=AssertionError):
            f.flora((0,0))
        self.assertEqual(survey.read_bytes(),original)
        cache = self.cache/'0_0.flora'
        self.assertTrue(sat.valid(cache,(0,0)))
        self.assertFalse(sat.valid(cache,(0,1)))
        self.assertEqual(len(np.fromfile(cache,dtype=tiles.POINT,offset=tiles.HEADER.size)),2)
        class Boundary:
            def transform(self,x,y):
                return np.where(x>f.origin.lon,1001.,999.),np.zeros_like(y)
        f.forward = Boundary()
        tiles.save_json(self.cache/'0_0.points.json',dict(measured=True,missing=[[1,0]]))
        h = np.zeros((200,200))
        h[100,99:101] = 12.
        rgb = np.zeros((200,200,3),np.uint8)
        with patch.object(sat,'plants',return_value=(h,rgb,[])), \
                patch.object(f,'surface',return_value=self.Flat()), patch.object(f,'obstacles',return_value=[]):
            f.flora((0,0))
        points = np.fromfile(cache,dtype=tiles.POINT,offset=tiles.HEADER.size)
        self.assertEqual(len(points),8)
        self.assertTrue((points['pos'][2:,1]>0).all())
        self.assertEqual(survey.read_bytes(),original)

    def test_bridge_flags_and_grades(self):
        record = {'level_rules':[dict(value=2)]}
        self.assertEqual(roads.split_rules(record),[(0.,1.,'ground')])
        record['road_flags'] = [dict(values=['is_bridge'],between=[.25,.75]),
                                dict(values=['is_tunnel'],between=[.5,1.])]
        self.assertEqual(roads.split_rules(record),[(0.,.25,'ground'),(.25,.5,'bridge'),(.5,1.,'skip')])
        s = np.arange(0.,201.,5.)
        obs = np.column_stack((np.arange(65.,136.,10.),np.full(8,4.8)))
        def profile(points):
            return roads.elevation_profile(s,np.zeros_like(s),60.,140.,(0.,200.),1,False,points)
        fitted,method = profile(obs)
        self.assertEqual(method,'lidar_fitted')
        self.assertAlmostEqual(fitted[20],4.8)
        self.assertEqual((fitted[0],fitted[-1]),(0.,0.))
        guessed,method = profile(obs[:2])
        self.assertEqual(method,'estimated')
        self.assertGreater(guessed[20],4.)
        self.assertLessEqual(np.abs(np.diff(guessed)).max(),5*.116)

    def test_road_tiles_share_deck_vertices_and_cache(self):
        worker = roads.Roads(self.directory,self.cache)
        xy = np.array([[-20.,0.],[420.,0.]])
        record = {'class':'primary','id':'overpass',
                  'road_flags':[dict(values=['is_bridge'],between=[.25,.75])]}
        rows = [(xy.min(0),xy.max(0),xy,record)]
        edges = []
        with patch.object(worker,'streets',return_value=(rows,roads.network(rows))), \
                patch.object(worker,'surface',return_value=self.Flat()):
            for col in (0,1):
                key = (0,col)
                worker.build(key)
                path = self.cache/f'0_{col}.roads'
                self.assertTrue(roads.valid(path,key))
                v = np.fromfile(path,dtype='<f4',offset=tiles.HEADER.size).reshape(-1,7)
                self.assertEqual(set(v[:,6]),{1,2,3,4})
                edge = v[(v[:,1]==200-col*400)&(v[:,6]==2)]
                self.assertTrue(len(edge) and (edge[:,2]>7).all())
                edges.append(set(map(tuple,edge[:,[0,2,4]])))
                parts = json.loads(path.with_suffix('.roads.json').read_text())['roads']
                self.assertTrue(any(r['bridge'] and r['elevation']=='estimated' for r in parts))
        self.assertEqual(*edges)
        path.write_bytes(path.read_bytes()[:-1])
        self.assertFalse(roads.valid(path,key))
        keep = {'0_0.roads','0_0.flora'}
        (self.cache/'0_0.flora').write_bytes(b'protected')
        stream.prune(self.cache,keep,0)
        self.assertTrue(all((self.cache/name).is_file() for name in keep))
        self.assertTrue((self.cache/'0_0.roads.json').is_file())
        self.assertFalse(path.exists())

    def test_bridge_cutoff_uses_each_road_length_in_both_passes(self):
        worker=roads.Roads(self.directory,self.cache)
        def line(name,length,y):
            xy=np.array([[0.,y],[length,y]])
            record={'id':name,'class':'primary',
                    'road_flags':[dict(values=['is_bridge'],between=[.49,.51])]}
            return xy.min(0),xy.max(0),xy,record
        rows=[line('half metre',25.,0.),line('three metres',150.,50.)]
        for order in (rows,rows[::-1]):
            with patch.object(worker,'streets',return_value=(order,roads.network(order))), \
                    patch.object(worker,'surface',return_value=self.Flat()):
                worker.build((0,0))
            profiles=json.loads((self.cache/'0_0.roads.json').read_text())['roads']
            self.assertEqual([(r['id'],r['elevation']) for r in profiles if r['bridge']],
                             [('three metres','estimated')])

    def test_y_bridge_welds_two_exits_across_cell_boundary(self):
        # A branch is digitised backwards. The shared mouth is three metres
        # from a tile boundary and the two exits have different source knots.
        def part(name,points,ramp=True):
            xy=np.array(points,dtype=float)
            flags=['is_bridge']+(['is_link'] if ramp else [])
            record={'id':name,'class':'trunk','road_flags':[dict(values=flags)]}
            return (xy.min(0),xy.max(0),xy,record)
        rows=[part('main',[(56,0),(197,0)],False),
              part('north',[(197,0),(212,3),(320,25)]),
              part('south',[(320,-25),(206,-1.8),(197,0)])]
        graph=roads.network(rows)
        self.assertEqual(len(graph[-1]),1)
        worker=roads.Roads(self.directory,self.cache)
        all_tri=[]
        with patch.object(worker,'streets',return_value=(rows,graph)), \
                patch.object(worker,'surface',return_value=self.Flat()):
            for col in (0,1):
                worker.build((0,col))
                v=np.fromfile(self.cache/f'0_{col}.roads',dtype='<f4',
                              offset=tiles.HEADER.size).reshape(-1,3,7).astype(float)
                v[:,:,1]+=col*400
                all_tri.extend(v)
        data=np.asarray(all_tri)
        deck=data[data[:,0,6]==2]
        shapes=sat.shapely.polygons(deck[:,:,:2])
        surface=sat.shapely.union_all(shapes)
        self.assertEqual(surface.geom_type,'Polygon')
        self.assertFalse(len(surface.interiors))
        self.assertAlmostEqual(surface.area,sum(sat.shapely.area(shapes)),places=3)
        self.assertTrue(sat.shapely.contains_xy(surface,0.,202.))
        self.assertFalse(sat.shapely.contains_xy(surface,0.,238.))
        rails=data[data[:,0,6]==4].reshape(-1,7)
        self.assertFalse(((rails[:,1]>=197)&(rails[:,1]<205)&(abs(rails[:,0])<2)).any())
        self.assertTrue(((rails[:,1]>220)&(rails[:,0]>3)).any())
        self.assertTrue(((rails[:,1]>220)&(rails[:,0]<-3)).any())
        self.assertEqual(roads.road_width(rows[1][3],.3),4.8)
        rows[1][3]['width_rules']=[dict(value=6.)]
        self.assertEqual(roads.road_width(rows[1][3],.3),6.)

    def test_parallel_decks_fit_between_ramps_preserving_mapped_widths(self):
        def part(name,y,level):
            xy=np.array([[0.,y],[100.,y]])
            return xy.min(0),xy.max(0),xy,dict(id=name,road_flags=[dict(values=['is_bridge'])],
                level_rules=[dict(value=level)],**{'class':'primary'})
        rows=[part('main',0,1),part('adjacent',6.5,1)]
        tree,paths=roads.network(rows)[3:5]
        s,coords,normals=roads.stations(rows[0][2],roads.split_rules(rows[0][3]))
        def width():
            return roads.deck_widths(0,rows,tree,paths,s,coords,normals,())[len(s)//2]
        self.assertLess(width(),6.5)
        rows[1][3]['level_rules']=[dict(value=2)]
        self.assertEqual(width(),8.)
        rows[1][3]['level_rules']=[dict(value=1)]
        rows[0][3]['width_rules']=[dict(value=7.)]
        self.assertEqual(width(),7.)

    def test_bridge_connects_ramps_but_does_not_float_at_an_isolated_bank(self):
        def line(name,a,b,bridge=False):
            xy = np.array([[a,0.],[b,0.]])
            flags = [dict(values=['is_bridge'])] if bridge else []
            return xy.min(0),xy.max(0),xy,{'id':name,'class':'primary','road_flags':flags}
        bridge = line('bridge',0.,150.,True)
        self.assertEqual(roads.network([bridge])[0],{})
        nodes = roads.network([bridge,line('ramp',150.,175.),line('road',175.,250.)])[0]
        self.assertGreater(nodes[(150.,0.)],nodes[(175.,0.)])
        self.assertGreater(nodes[(175.,0.)],0.)
        self.assertNotIn((250.,0.),nodes)

    def test_lod_follows_terrain_and_prediction(self):
        radius = 2483.55
        self.assertEqual(len(set(lod.coverage(radius, 0, 0))), 177)
        p = (-2, 1, -800, 400, 0, 0, 1)
        blocks = set(lod.demands(p, radius, 'blocks'))
        crowns = set(lod.demands(p, radius, 'crowns'))
        self.assertEqual((len(blocks), len(crowns)), (168, 176))
        self.assertIn((-9, 1), blocks)
        self.assertNotIn((-10, 1), blocks)
        self.assertNotIn((-2, 1), crowns)
        self.assertNotIn((-1, 0), blocks)
        self.assertIn((-1, 0), crowns)
        self.assertIn((-10, 1), lod.demands((*p[:4], -40, 0, 1), radius, 'blocks'))
        for mode in (0, 2):
            self.assertFalse(lod.demands((*p[:6], mode), radius, 'crowns'))
        self.assertFalse(lod.demands(p, 0, 'blocks'))
        self.assertLess(len(lod.demands(p, 1000, 'blocks')), len(blocks))

    def test_lod_report_range_guard(self):
        channel = self.cache / 'follow-42.txt'
        original = '0 -1 0.1 -400 7.3 0.0 1'
        for text, radius in (('', 0), (' 2483.55', 2483.55)):
            channel.write_text(original + text)
            self.assertEqual(stream.position(channel), (0,-1,.1,-400,7.3,0.,1,radius))
        for text in (' NaN', ' 16000', ' 2000 0', ' -1'):
            channel.write_text(original + text)
            self.assertIsNone(stream.position(channel))

    def test_coarse_canopy_and_safe_eviction(self):
        far = lod.Distant(self.directory, self.cache)
        far.measured = True
        data = np.zeros(5, dtype=tiles.POINT)
        data['pos'] = [[0, 0, 9], [1, 2, 12], [20, 2, 25], [2, 23, 1], [200, 15, 20]]
        data['cls'] = [3, 5, 6, 4, 5]
        with patch.object(far, 'forward') as forward, patch.object(far, 'surface') as ground, \
                patch.object(far, 'survey_km', return_value=(data, 'fixture')) as survey:
            forward.transform_bounds.return_value = (225, 225, 625, 625)
            ground.return_value.height.return_value = 0.
            far.crowns((0, 0))
            survey.assert_called_once_with(0, 0, coarse=True)
        path = self.cache / '0_0.crowns'
        self.assertTrue(lod.ready(path, (0, 0), 'crowns'))
        self.assertFalse(lod.ready(path, (0, 0), 'blocks'))
        rows = np.fromfile(path, dtype='<f4', offset=16).reshape(-1, 8)
        np.testing.assert_array_equal(rows[:, [0,1,3]], [[1,2,12]])
        path.write_bytes(path.read_bytes()[:-1])
        self.assertFalse(lod.ready(path, (0, 0), 'crowns'))
        stream.prune(self.cache, {path.name}, 0)
        self.assertTrue(path.is_file())
        stream.prune(self.cache, set(), 0)
        self.assertFalse(path.exists())

    def test_appearance_hints_follow_feature_ids(self):
        rows = [{'id': 'first'}, {'id': 'second'}, {'id': 'first'}]
        hints = {'class': 'office', 'num_floors': 4, 'roof_shape': 'flat', 'facade_color': '#bc8844'}
        tiles.describe(rows, [{'id': 'first', 'properties': dict(hints, unused=True)}])
        self.assertEqual(rows[1], {'id': 'second'})
        self.assertEqual(rows[0], dict(hints, id='first'))
        self.assertEqual(rows[2], rows[0])

    def test_image_selection_and_fallback(self):
        with patch.dict(os.environ, {'XOVIUM_ROOF_GEOTIFF': ''}):
            self.assertEqual(roofs.layer(self.directory, self.cache), (None, None))
            (self.directory / 'scene.json').write_text('{"survey": {}}')
            self.assertEqual(roofs.layer(self.directory, self.cache), (self.cache / 'roofs-swiss', None))
            os.environ['XOVIUM_ROOF_GEOTIFF'] = str(self.directory / 'missing.tif')
            with self.assertRaisesRegex(ValueError, 'GeoTIFF'):
                roofs.layer(self.directory, self.cache)

    def test_local_geotiff_orientation_coverage_and_eviction(self):
        import rasterio
        path = self.directory / 'aerial.tif'
        key = (-3, 5)
        bounds = self.source.bounds(key, roofs.SPAN/2)
        grid = np.zeros((3, 32, 32), dtype=np.uint8)
        grid[:, :16, :16] = np.array([202, 11, 42])[:, None, None]
        grid[:, 16:, 16:] = np.array([18, 30, 95])[:, None, None]
        with rasterio.open(path, 'w', driver='GTiff', width=32, height=32, count=3,
                           dtype='uint8', crs='EPSG:4326', nodata=0,
                           transform=rasterio.transform.from_bounds(*bounds, 32, 32)) as src:
            src.write(grid)
        with patch.dict(os.environ, {'XOVIUM_ROOF_GEOTIFF': str(path)}):
            root, local = roofs.layer(self.directory, self.cache)
            self.assertNotEqual(root.name, 'roofs-swiss')
            provider = roofs.RoofSource(self.directory, self.cache, root, local)
            with patch.object(provider, 'photo_km', side_effect=AssertionError('unexpected network')):
                provider.build(key)
        tile = provider.target(key)
        self.assertTrue(roofs.ready(tile, key))
        self.assertFalse(roofs.ready(tile, (3, 5)))
        pixels = np.fromfile(tile, np.uint8, offset=16, count=4*roofs.SIZE**2).reshape(roofs.SIZE, roofs.SIZE, 4)
        self.assertEqual(pixels[256, 256].tolist(), [42, 11, 202, 255])
        self.assertEqual(pixels[768, 768].tolist(), [95, 30, 18, 255])
        self.assertEqual(pixels[256, 768, 3], 0)
        stream.prune(self.cache, {str(tile.relative_to(self.cache))}, 0)
        self.assertTrue(tile.exists() and tile.with_suffix('.roof.json').exists())
        tile.write_bytes(tile.read_bytes()[:64])
        self.assertFalse(roofs.ready(tile, key))
        stream.prune(self.cache, set(), 0)
        self.assertFalse(tile.exists() or tile.with_suffix('.roof.json').exists())
        self.assertTrue(path.exists())

    def test_cold_queue_respects_inflight_keys_and_retry_deadlines(self):
        ahead=tiles.demands((0,0,0,0,0,25,1),False)
        busy={ahead[0]:object(),ahead[2]:object()}
        failed={ahead[1]:(15.,4),ahead[3]:(12.,4)}
        choices=list(stream.candidates(ahead,busy,failed,12.))
        self.assertEqual(choices,ahead[3:])
        self.assertEqual(next(stream.candidates(ahead,busy,failed,15.)),ahead[1])
        turned=tiles.demands((9,0,3600,0,20,0,1),False)
        self.assertEqual(next(stream.candidates(turned,busy,failed,12.)),(9,0))

    def test_cold_near_and_distant_jobs_share_only_matching_sources(self):
        from concurrent.futures import ThreadPoolExecutor
        near=self.source
        far=lod.Distant(self.directory,self.cache)
        def fetch(bounds,release,path):
            path.write_text('{"features":[]}')
        with patch.object(tiles,'buildings',side_effect=fetch) as download, ThreadPoolExecutor(4) as pool:
            pages=list(pool.map(lambda source: source.block(0,0),[near,far,near,far]))
            self.assertTrue(all(g is pages[0] for g in pages))
            self.assertEqual(download.call_count,1)
            other=tiles.Source(self.directory,self.directory/'other')
            other.block(0,0)
            self.assertEqual(download.call_count,2)
        with patch.object(far,'_read_survey',return_value=(np.empty(0),'test')) as read, ThreadPoolExecutor(3) as pool:
            list(pool.map(lambda _:far.survey_km(2683,1250,coarse=True),range(5)))
            read.assert_called_once_with(2683,1250,True,False)
            far.survey_km(2683,1250)
            read.assert_called_with(2683,1250,False,False)

    def test_shared_terrain_retains_grid_and_origin(self):
        # A terrain page is shared, but surfaces with different zeroes must
        # never inherit each other's relative vertex heights.
        from concurrent.futures import ThreadPoolExecutor
        from io import BytesIO
        from PIL import Image
        import terrain
        buf=BytesIO()
        Image.new('RGB',(256,256),(130,0,0)).save(buf,format='PNG')
        tiles._flight_terrain.cache_clear()
        self.addCleanup(tiles._flight_terrain.cache_clear)
        far=lod.Distant(self.directory,self.cache)
        with patch.object(terrain.requests,'get') as get, ThreadPoolExecutor(3) as pool:
            get.return_value.content=buf.getvalue()
            surfaces=list(pool.map(lambda s:s.surface(),[self.source,far,self.source]))
            self.assertIs(surfaces[0],surfaces[1])
            self.assertAlmostEqual(surfaces[0].height(0.,0.),92.)
            self.assertEqual(get.call_count,1)
            shifted=tiles._flight_terrain(47.39,8.53,14,32,430.)
            self.assertAlmostEqual(shifted.height(0.,0.),82.)
            for idx in range(50):
                shifted.pixel(256*idx,0)
            self.assertLessEqual(len(shifted.tiles),48)

    def test_prefetch_and_teleport(self):
        still = (0, 0, 0, 0, 0, 0, 1)
        self.assertEqual(len(tiles.demands(still, False)), 25)
        self.assertEqual(len(tiles.demands(still, True)), 9)
        self.assertEqual(tiles.demands((*still[:6], 0), True), [])
        east = tiles.demands((0, 0, 0, 40, 0, 28, 1), False)
        self.assertEqual(east[0], (0, 0))
        self.assertLess(east.index((0, 1)), east.index((0, -1)))
        self.assertIn((0, 3), east)
        west = tiles.demands((-17, 0, -6800, -60, 0, -29, 1), False)
        self.assertIn((-17, -3), west)
        self.assertTrue(set(east).isdisjoint(west))
        self.assertEqual([tiles.index(v) for v in (-601, -600, -200, 199.99, 200)], [-2, -1, 0, 0, 1])

    def test_swiss_lookup_skips_coarse_overview(self):
        (self.directory / 'scene.json').write_text(json.dumps(dict(self.source.scene, survey={})))
        r = roofs.RoofSource(self.directory, self.cache, *roofs.layer(self.directory, self.cache))
        with patch.object(roofs, 'swiss_assets', return_value={}) as lookup:
            self.assertIsNone(r.photo_km(2683, 1250))
            self.assertIsNone(r.photo_km(2683, 1250))
            self.assertEqual(lookup.call_count, 1)
            suffixes = lookup.call_args.args[2]
            self.assertTrue('z_0.1_2056.tif'.endswith(suffixes))
            self.assertFalse('z_2_2056.tif'.endswith(suffixes))
        r.photo_km.cache_clear()

    def test_seam_and_frame(self):
        origin = self.source.origin
        def geo(e, n):
            return [origin.lon + e / origin.lon_scale, origin.lat + n / tiles.METRES]
        ring = [geo(e, n) for e, n in [(190, 405), (230, 405), (230, 435), (190, 435), (190, 405)]]
        feature = {'id': 'edge', 'properties': {'height': 9.0},
                   'geometry': {'type': 'Polygon', 'coordinates': [ring]}}
        self.assertEqual(tiles.ownership(feature, origin), (1, 1))
        def fetch(bounds, release, output):
            output.write_text(json.dumps({'features': [feature]}))
        ground = type('Flat', (), {'origin': origin, 'height': lambda s, e, n: 7.0})()
        with patch.object(tiles, 'buildings', side_effect=fetch) as download, \
                patch.object(self.source, 'surface', return_value=ground):
            self.source.mesh((1, 0))
            self.source.mesh((1, 1))
            far = lod.Distant(self.directory, self.cache)
            with patch.object(far, 'surface', return_value=ground):
                far.blocks((1, 1))
            path = self.cache / '1_1.blocks'
            self.assertTrue(lod.ready(path, (1, 1), 'blocks'))
            proxy = np.fromfile(path, dtype='<f4', offset=16)
            np.testing.assert_allclose(proxy[:4], [20., -190., 5.5, 16.])
            self.assertEqual(download.call_count, 1)
        self.assertEqual((self.cache / '1_0.mesh').stat().st_size, tiles.HEADER.size)
        self.assertFalse(tiles.ready(self.cache / '1_0.mesh', (1, 0), False, nonempty=True))
        self.assertTrue(tiles.ready(self.cache / '1_1.mesh', (1, 1), False, nonempty=True))
        points = np.fromfile(self.cache / '1_1.mesh', dtype='<f4', offset=16).reshape(-1, 3)
        world = points + (400, 400, 0)
        np.testing.assert_allclose(world.min(axis=0), [405., 190., 6.5])
        np.testing.assert_allclose(world.max(axis=0), [435., 230., 16.])
        self.source.points((1, 1))
        cloud = np.fromfile(self.cache / '1_1.points', dtype=tiles.POINT, offset=16)
        self.assertGreater(len(cloud), 0)
        self.assertTrue((cloud['cls'] == 6).all())
        self.assertLessEqual(cloud['pos'][:, 2].max(), 16.)
        self.assertFalse(json.loads((self.cache / '1_1.points.json').read_text())['measured'])

    def test_measured_neighbouring_cells(self):
        data = np.zeros(3, dtype=tiles.POINT)
        data['pos'] = [[199, 31, 5], [200, 32, 6], [201, 33, 7]]
        data['cls'] = [2, 3, 6]
        self.source.measured = True
        with patch.object(self.source, 'forward') as forward, \
                patch.object(self.source, 'survey_km', return_value=(data, 'fixture')):
            forward.transform_bounds.return_value = (225, 225, 625, 625)
            for cell in ((0, 0), (1, 0)):
                self.source.points(cell)
        left = np.fromfile(self.cache / '0_0.points', dtype=tiles.POINT, offset=16)
        right = np.fromfile(self.cache / '1_0.points', dtype=tiles.POINT, offset=16)
        self.assertEqual((len(left), len(right)), (1, 2))
        np.testing.assert_allclose(right['pos'] + (400, 0, 0), data['pos'][1:])
        self.assertEqual(right['cls'].tolist(), [3, 6])

    def test_cache_integrity_pruning_and_atomic_write(self):
        key = (1, -3)
        path = tiles.target(self.cache, key, True)
        tiles.publish(self.cache, key, np.zeros(3, tiles.POINT), True, {})
        self.assertTrue(tiles.ready(path, key, True))
        self.assertFalse(tiles.ready(path, (0, 0), True))
        self.assertFalse(tiles.ready(path, key, False))
        original = path.read_bytes()
        def fail(f):
            f.write(b'bad')
            raise RuntimeError()
        with self.assertRaises(RuntimeError):
            tiles.atomic(path, fail)
        self.assertEqual(path.read_bytes(), original)
        path.write_bytes(original[:-1])
        self.assertFalse(tiles.ready(path, key, True))
        personal = self.cache / 'notes.txt'
        personal.write_text('leave me')
        stream.prune(self.cache, {path.name}, 0)
        self.assertTrue(path.exists())
        stream.prune(self.cache, set(), 0)
        self.assertFalse(path.exists())
        self.assertTrue(personal.exists())

    def test_empty_seed(self):
        (self.directory / 'footprints.geojson').write_text('{"features":[]}')
        tiles.seed(self.directory, self.cache)
        for points in (False, True):
            path = tiles.target(self.cache, (0, 0), points)
            self.assertTrue(tiles.ready(path, (0, 0), points))
            self.assertEqual(path.stat().st_size, 16)


if __name__ == '__main__':
    unittest.main()
