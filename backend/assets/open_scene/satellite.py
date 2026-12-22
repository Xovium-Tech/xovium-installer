"""Anonymous window reads for simulated foliage. Never writes the survey channel."""
import struct
import json
from math import asinh, floor, pi, radians, tan
import os

import numpy as np
import rasterio
from rasterio.features import rasterize
from rasterio.windows import Window
from rasterio.warp import transform
import shapely

from stream_tiles import HEADER, MAX_POINTS, POINT, SIDE, Source, atomic, ready, save_json, target

CANOPY = ('https://dataforgood-fb-data.s3.amazonaws.com/forests/v2/global/'
          'dinov3_global_chm_v2_ml3/chm/{}.tif')
ESA = 'https://esa-worldcover{}.s3.eu-central-1.amazonaws.com/'
CREDIT = 'WRI and Meta canopy height v2, ESA WorldCover 2021, modified Copernicus Sentinel-2 data'
SYNTH = 128  # private marker in .flora only, removed before drawing


def address(lat, lon):
    # The v2 imagery uses 10-digit quadkeys and 32768 x 32768 Mercator tiles.
    x = min(1023, max(0, floor((lon+180)/360*1024)))
    y = min(1023, max(0, floor((1-asinh(tan(radians(lat)))/pi)*512)))
    return x, y


def quadkey(x, y):
    return ''.join(str(((x >> i) & 1)+2*((y >> i) & 1)) for i in reversed(range(10)))


def esa_url(lat, lon, rgb):
    step = 1 if rgb else 3
    x, y = floor(lon/step)*step, floor(lat/step)*step
    row = ('N' if y >= 0 else 'S') + f'{abs(y):02d}'
    tile = row + ('E' if x >= 0 else 'W') + f'{abs(x):03d}'
    prefix = f'rgbnir/2021/{row}/' if rgb else 'v200/2021/map/'
    name = 'S2RGBNIR' if rgb else 'Map'
    return ESA.format('-s2' if rgb else '')+prefix+f'ESA_WorldCover_10m_2021_v200_{tile}_{name}.tif'


def urls(bounds, kind):
    w,s,e,n = bounds
    if kind == 'chm':
        x,y = address(n,w)
        u,v = address(s,e)
        return [CANOPY.format(quadkey(i,j)) for i in range(x,u+1) for j in range(y,v+1)]
    return sorted({esa_url(a,b,kind=='rgb') for a in (s,n) for b in (w,e)})


def read_grid(bounds, size, kind):
    """Sample pixel centres, including across COG and UTM-independent grid seams."""
    bands = 4 if kind=='rgb' else 1
    out = np.zeros((bands,size,size), dtype=np.float32)
    found = np.zeros((size,size),dtype=bool)
    west,south,east,north = bounds
    step = (np.arange(size)+.5)/size
    lon = west + step*(east-west)
    lat = north + step*(south-north)
    errors = []
    with rasterio.Env(GDAL_DISABLE_READDIR_ON_OPEN='EMPTY_DIR', GDAL_HTTP_TIMEOUT='18',
                      GDAL_HTTP_CONNECTTIMEOUT='7', GDAL_HTTP_MULTIRANGE='YES'):
        for url in urls(bounds,kind):
            try:
                with rasterio.open(url, driver='GTiff') as src:
                    if src.count != bands or src.crs.to_epsg() != (3857 if kind=='chm' else 4326):
                        raise ValueError(f'Unexpected satellite grid in {url}')
                    xx,yy = transform('EPSG:4326',src.crs,lon,lat)
                    u,v = (~src.transform)*(np.asarray(xx),np.asarray(yy))
                    ix = np.flatnonzero((u>=0)&(u<src.width))
                    iy = np.flatnonzero((v>=0)&(v<src.height))
                    if not len(ix) or not len(iy):
                        continue
                    # Select an overview for distant cells. Sample exactly on the
                    # common local grid rather than stretching clipped edge reads.
                    factor = max([1]+[z for z in src.overviews(1) if z <= abs(u[1]-u[0])])
                    x, y = (u[ix]/factor).astype(int), (v[iy]/factor).astype(int)
                    x0,y0 = x.min(),y.min()
                    w,h = x.max()-x0+1,y.max()-y0+1
                    window = Window(x0*factor,y0*factor,w*factor,h*factor)
                    raw = src.read(window=window,out_shape=(bands,h,w),masked=True)
                    data = raw.filled(0)[:,(y-y0)[:,None],x-x0]
                    out[:,iy[:,None],ix] = data
                    found[iy[:,None],ix] = True
            except rasterio.errors.RasterioIOError as exc:
                errors.append(str(exc)[:155])
    if not found.any() and errors:
        raise OSError('; '.join(errors))
    return out,found


def plants(bounds,size,detail):
    # Zero in a present height tile is meaningful (e.g. bare ground).
    errors = []
    try:
        ch, valid = read_grid(bounds,size,'chm')
        height = np.where((ch[0]>=1)&(ch[0]<=65),ch[0],0.)
    except (OSError,ValueError) as exc:
        errors.append(str(exc))
        height = np.zeros((size,size),np.float32)
        valid = np.zeros_like(height,bool)
    colour = np.full((size,size,3),(74,110,56),np.uint8)
    if detail or not valid.all():
        try:
            cover, _ = read_grid(bounds,size,'cover')
            # Keep mapped shrubland even when the height model misses low plants.
            # Coarser tree cover fills only unavailable height tiles.
            yy,xx=np.indices(height.shape)
            seed = ((xx*113+yy*73+xx*yy*17)%173)/173.
            shrubs = (cover[0]==20)&(height<1)&(seed>.48)
            height[shrubs] = 1.1 + 1.4*seed[shrubs]
            trees = (cover[0]==10)&~valid
            height[trees] = 7+10*seed[trees]
            height[(cover[0]==80)&(height<4)] = 0
        except (OSError,ValueError) as exc:
            if not valid.any():
                raise OSError('Canopy and land cover unavailable: '+' '.join(errors+[str(exc)])) from exc
            errors.append(str(exc))
    if detail:
        try:
            rgb, _ = read_grid(bounds,size,'rgb')
            red,green,blue,nir = rgb
            ndvi = (nir-red)/np.maximum(nir+red,1)
            light = np.clip(np.sqrt(green*.001),.46,1.42)
            warmth = np.clip((red-blue)/25.,-18,24)
            foliage = np.stack([64*light+warmth, 95*light+24*ndvi,
                                 55*light-.48*warmth],axis=2)
            mask = (green>0)&(nir>0)
            colour[mask] = np.clip(foliage[mask],18,186).astype('u1')
        except (OSError,ValueError) as exc:
            errors.append(str(exc))
    return height,colour,errors


def missing_mask(source,key,north,east,missing):
    if not source.measured:
        return np.ones(north.shape,dtype=bool)
    if not missing:
        return np.zeros(north.shape,dtype=bool)
    origin=source.origin
    from terrain import METRES
    x,y=source.forward.transform(origin.lon+(east+SIDE*key[1])/origin.lon_scale,
                                 origin.lat+(north+SIDE*key[0])/METRES)
    return np.logical_or.reduce([(np.floor(x/1000)==a)&(np.floor(y/1000)==b) for a,b in missing])


def exclude(height,key,polygons):
    if not polygons:
        return
    affine=rasterio.transform.from_origin((key[1]-.5)*SIDE,(key[0]+.5)*SIDE,
                                           SIDE/len(height),SIDE/len(height))
    height[rasterize(polygons,out_shape=height.shape,transform=affine,all_touched=True).astype(bool)] = 0


def generate(key, surface, height, colour, available, budget):
    """Ground and five leaf hits per occupied two-metre bin, capped before allocation."""
    y,x = np.nonzero((height>=1)&available)
    seed = ((key[0]&0xffffffff)<<32) | (key[1]&0xffffffff)
    rng = np.random.default_rng(seed)
    if len(y)>budget//6:
        sel=rng.choice(len(y),budget//6,replace=False)
        y,x = y[sel],x[sel]
    data = np.zeros((len(y),6),dtype=POINT)
    if len(y):
        n,e = SIDE/2-1-y*2, x*2+1-SIDE/2
        floor_z = np.fromiter((surface.height(float(b+key[1]*SIDE),float(a+key[0]*SIDE))
                               for a,b in zip(n,e)),dtype=np.float32,count=len(n))
        h = height[y,x,None]
        data['pos'][:,:,0] = n[:,None]+rng.uniform(-.91,.91,(len(n),6))
        data['pos'][:,:,1] = e[:,None]+rng.uniform(-.91,.91,(len(n),6))
        data['pos'][:,:,2] = floor_z[:,None]
        data['pos'][:,1:,2] += h*np.column_stack((np.ones(len(n)),rng.uniform(.52,1,(len(n),4))))
        data['cls'][:,0]=2
        data['cls'][:,1:]=SYNTH+np.where(h<2.8,3,np.where(h<5,4,5))
        data['rgb'][:]=colour[y,x,None,:]
    return data.ravel()


def valid(path,key):
    try:
        with path.open('rb') as f:
            tag,n,e,count=HEADER.unpack(f.read(HEADER.size))
            return (tag==b'XVG1' and (n,e)==key and 0<=count<=MAX_POINTS and
                    os.fstat(f.fileno()).st_size==HEADER.size+count*POINT.itemsize)
    except (OSError,ValueError,struct.error):
        return False


class Foliage(Source):
    def obstacles(self,key):
        polygons=[]
        anchor=tuple((v+2)//5*5 for v in key)
        # Reuse the building and street downloads. No network request per tree.
        try:
            groups=self.block(*anchor)
            for i in (-1,0,1):
                for j in (-1,0,1):
                    for feat in groups.get((key[0]+i,key[1]+j),()):
                        if feat['properties'].get('is_underground'):
                            continue
                        polygons.append(shapely.transform(shapely.geometry.shape(feat['geometry']),
                                                          self.origin.local,interleaved=False))
        except (OSError,ValueError) as exc:
            print('[OpenScene] No footprint mask',key,str(exc)[:120],flush=True)
        road=self.cache/('%d_%d.roads.json'%key)
        if road.is_file():
            for r in json.loads(road.read_text())['roads']:
                if r['width']>=3:
                    polygons.append(shapely.LineString(r['xy']).buffer(.43*r['width']))
        return polygons

    def flora(self,key):
        actual=np.empty(0,dtype=POINT)
        missing=[]
        if self.measured:
            path=target(self.cache,key,True)
            if not ready(path,key,True):
                self.points(key)
            meta=json.loads(path.with_suffix('.points.json').read_text())
            missing=meta.get('missing',[])
            data=np.fromfile(path,dtype=POINT,offset=HEADER.size)
            actual=data[(data['cls']>=2)&(data['cls']<=5)]
        errors=[]
        extra=np.empty(0,dtype=POINT)
        if not self.measured or missing:
            height,colour,errors=plants(self.bounds(key),200,True)
            y,x=np.indices(height.shape)
            mask=missing_mask(self,key,199.-2*y,2*x-199.,missing)
            exclude(height,key,self.obstacles(key))
            # Reserve a proportional share at a partial Swiss boundary. Do
            # not let a dense survey on one side crowd out the entire gap.
            capacity=MAX_POINTS-int((mask&(height>=1)).sum())*6
            if len(actual)>capacity:
                actual=actual[np.random.default_rng(42).choice(len(actual),capacity,replace=False)]
            extra=generate(key,self.surface(),height,colour,mask,MAX_POINTS-len(actual))
        points=np.concatenate((actual,extra))
        path=self.cache/('%d_%d.flora'%key)
        def write(f):
            f.write(HEADER.pack(b'XVG1',*key,len(points)))
            points.tofile(f)
        save_json(path.with_suffix('.flora.json'),dict(measured_samples=len(actual),
            estimated_samples=len(extra),missing_lidar_km=missing,credit=CREDIT if len(extra) else None,
            warnings=errors))
        atomic(path,write)


def distant(source,key,missing):
    height,_,_=plants(source.bounds(key),40,False)
    y,x=np.indices(height.shape)
    north,east=195.-10*y,10*x-195.
    available=missing_mask(source,key,north,east,missing)
    surface=source.surface()
    for i,j in zip(*np.nonzero((height>=3)&available)):
        n,e,h=float(north[i,j]),float(east[i,j]),float(height[i,j])
        tone=(n*.3787+e*.1939)%1
        n+=5*(tone-.5)
        e+=5*((tone*17)%1-.5)
        g=surface.height(e+key[1]*SIDE,n+key[0]*SIDE)
        r=min(7.,1.4+h*.31)
        yield (n,e,g+.26*h,g+h,r,0,r*.91,tone)


def swiss_seed_available(latitude,longitude):
    """The editor importer requires both products across its entire 400 m crop."""
    from cloud import swiss_assets
    from pyproj import Transformer
    from terrain import Origin
    box=Origin(latitude,longitude).bounds(SIDE/2)
    w,s,e,n=Transformer.from_crs(4326,2056,always_xy=True).transform_bounds(*box)
    required={f'{i}-{j}' for i in range(floor(w/1000),floor(e/1000)+1)
              for j in range(floor(s/1000),floor(n/1000)+1)}
    for collection,suffix in [('swisssurface3d','.copc.laz'),('swissimage-dop10','_0.1_2056.tif')]:
        if not required.issubset(swiss_assets(collection,box,suffix)):
            return False
    return True


if __name__=='__main__':
    import sys
    print('survey' if swiss_seed_available(float(sys.argv[1]),float(sys.argv[2])) else 'stream')
