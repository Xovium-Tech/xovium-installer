"""Streaming Overture roads and graded bridge decks in the terrain's local frame."""
from functools import lru_cache
from dataclasses import dataclass
import json
from math import ceil, floor
import os
import struct
import numpy as np
import shapely
from stream_tiles import HEADER, SIDE, Source, atomic, save_json

# Each triangle vertex has local north/east, up, cross/along metres, half width
# and a material code. Only deck triangles participate in bridge collision.
MAX_VERTICES = 450000
WIDTH = {'motorway': 10., 'trunk': 8., 'primary': 8., 'secondary': 7.,
         'tertiary': 6.5, 'residential': 5., 'living_street': 4.5,
         'unclassified': 5., 'service': 3.4, 'track': 3., 'cycleway': 2.2,
         'footway': 1.8, 'path': 1.7, 'steps': 1.6, 'pedestrian': 3.4}
FIELDS = ('id','geometry','class','subtype','road_flags','width_rules','level_rules')


def valid(path,key):
    try:
        with path.open('rb') as f:
            tag,n,e,count=HEADER.unpack(f.read(HEADER.size))
            return (tag==b'XRD1' and (n,e)==key and 0<=count<=MAX_VERTICES and count%3==0
                    and os.fstat(f.fileno()).st_size==HEADER.size+count*28)
    except (OSError,struct.error):
        return False


def fetch(bounds,release):
    # Read only the columns needed by the simulator. Keep the release aligned
    # with buildings and use the reader's anonymous public data connection.
    from overturemaps import record_batch_reader
    reader=record_batch_reader('segment',bbox=bounds,release=release)
    if reader is None:
        raise OSError('No Overture segment reader')
    for batch in reader:
        for record in batch.select(list(FIELDS)).to_pylist():
            if record['subtype']!='road' or record['class'] not in WIDTH:
                continue
            geom=shapely.from_wkb(record.pop('geometry'))
            if geom.geom_type!='LineString' or geom.is_empty:
                continue
            record['xy']=shapely.get_coordinates(geom).tolist()
            yield record


def interval(rule):
    a,b=rule.get('between') or (0.,1.)
    return max(0.,a),min(1.,b)


def match(rules,ratio,default):
    return next((r['value'] for r in rules or () if interval(r)[0]<=ratio<interval(r)[1]),default)


def split_rules(record):
    # Flags refer to normalised distances along the whole polyline. A positive
    # rendering level alone never creates a bridge. Suppress underground roads.
    flags=record.get('road_flags') or []
    cuts=sorted({0.,1.,*(t for r in flags for t in interval(r))})
    ranges=[]
    for a,b in zip(cuts,cuts[1:]):
        mid=(a+b)*.5
        active={f for r in flags if interval(r)[0]<=mid<interval(r)[1] for f in r['values']}
        kind=('skip' if active.intersection(('is_tunnel','is_underground','is_covered_by_building'))
              else 'bridge' if 'is_bridge' in active else 'ground')
        if ranges and ranges[-1][2]==kind:
            ranges[-1]=(ranges[-1][0],b,kind)
        else:
            ranges.append((a,b,kind))
    return ranges


def stations(xy,intervals,joins=()):
    # Compute samples on the uncut source. Adjacent owners share the exact
    # same edge points and tangents, even across a curved, elevated span.
    xy=np.asarray(xy,dtype=float)
    xy=xy[np.r_[True,np.linalg.norm(np.diff(xy,axis=0),axis=1)>.01]]
    if len(xy)<2:
        return None
    d=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(xy,axis=0),axis=1))]
    total=d[-1]
    if total<.25 or total>200000:
        return None
    cuts=[d,np.linspace(0,total,ceil(total/6)+1),
          np.array([a for r in intervals for a in r[:2]])*total]
    for v in xy.T:
        for i in np.flatnonzero(np.diff(np.floor(v/SIDE+.5))):
            a,b=v[i:i+2]
            borders=np.arange(floor(min(a,b)/SIDE+.5),floor(max(a,b)/SIDE+.5))*SIDE+SIDE*.5
            cuts.append(d[i]+(borders-a)/(b-a)*(d[i+1]-d[i]))
    s=np.unique(np.clip(np.round(np.concatenate(cuts),5),0,total))
    s=s[np.r_[True,np.diff(s)>.001]]
    if len(s)<2:
        return None
    for sign,extra in joins:
        if sign==1:
            s=np.r_[extra,s[s>extra[-1]+.001]]
        else:
            s=np.r_[s[s<s[-1]-extra[-1]-.001],s[-1]-extra[::-1]]
    coords=np.stack([np.interp(s,d,v) for v in xy.T],axis=1)
    # Estimate the tangent over metres of the source path, independent of
    # extra cuts at a bridge flag, cell boundary or the opposite branch.
    # Adjacent millimetre-spaced cuts must not turn a four-metre verge back
    # through the previous triangle.
    tangent=np.column_stack([np.interp(s+5.,d,v)-np.interp(s-5.,d,v) for v in xy.T])
    tangent/=np.maximum(np.linalg.norm(tangent,axis=1,keepdims=True),.001)
    normal=tangent[:,::-1]*(-1,1)
    return s,coords,normal


def layer(record,start,end):
    # A bridge may cross different underlying roads at different fractions.
    return max((rule['value'] for rule in record.get('level_rules') or ()
                if interval(rule)[1]>start and interval(rule)[0]<end),default=1)


def crossing_height(level,foot):
    # These are default clearances, never a conversion of Overture's level to metres.
    return 3.3 if foot else (10.4 if level>1 else 5.25)


def elevation_profile(s,ground,start,end,limits,level,foot,observations=(),joins=(0.,0.)):
    """Fit class 17 returns in the terrain frame or use the bank-to-bank grade.
    Shared elevated endpoints are constrained separately from the approach slopes.
    """
    length=end-start
    left,right=limits
    centre=(start+end)*.5
    banks=np.interp([start,end],s,ground)
    grade=np.clip((banks[1]-banks[0])/length,-.08,.08)
    clearance=min(crossing_height(level,foot),.12*length)
    base=max(banks.mean(),np.interp(centre,s,ground)+clearance)
    z=base+grade*(s-centre)
    method='estimated'
    if len(observations)>=5:
        dist,height=np.asarray(observations).T
        ok=(dist>=start)&(dist<=end)&np.isfinite(height)
        abs_h=height-np.interp(dist,s,ground)
        ok&=(abs_h>.55)&(abs_h<120.)
        # Stacked interchanges can contain two deck surfaces at the same XY.
        # Fit the appropriate vertical cluster instead of averaging the decks.
        if ok.sum()>=8 and np.ptp(abs_h[ok])>5.:
            mask=ok & ((abs_h>7.5) if level>1 else (abs_h<7.5))
            if mask.sum()>=5:
                ok=mask
        if ok.sum()>=5 and np.ptp(dist[ok])>.22*length:
            a,b=dist[ok],height[ok]
            ids=((a-start)/max(4.,length/12)).astype(int)
            centres=[(np.median(a[ids==k]),np.median(b[ids==k])) for k in np.unique(ids)]
            if len(centres)>=2:
                p,q=np.asarray(centres).T
                grade=np.clip(np.polyfit(p-centre,q,1)[0],-.085,.085)
                offset=np.median(q-grade*(p-centre))
                z=offset+grade*(s-centre)
                method='lidar_fitted'
    # Constrain the height by the available road length on both sides. A ramp
    # should never jump to full height on a short connector or end at a seam.
    lo=max(left,start-80)
    hi=min(right,end+80)
    h=np.maximum(z-ground,min(clearance,.8))
    approach=np.maximum(0.,np.minimum((s-lo)*.115+joins[0],(hi-s)*.115+joins[1]))
    h=np.minimum(h,approach)
    # Ease the abrupt slope break where the approach reaches deck height.
    for _ in range(2):
        prior=h.copy()
        h[1:-1]=prior[1:-1]*.55+.45*(prior[:-2]+(prior[2:]-prior[:-2])*
                    (s[1:-1]-s[:-2])/(s[2:]-s[:-2]))
    return ground+h,method


def node_key(p):
    return round(float(p[0]),2),round(float(p[1]),2)


def road_width(r,t):
    # A motorway slip road without explicit widths usually carries one lane,
    # whereas the main line can carry several. Mapped widths take precedence.
    w=WIDTH[r['class']]
    if w>=6.5 and any('is_link' in rule['values'] and interval(rule)[0]<=t<interval(rule)[1]
                     for rule in r.get('road_flags') or ()):
        w=4.8
    return min(28.,max(1.,match(r.get('width_rules'),t,w)))


@dataclass
class Fork:
    # Each arm is (street index, direction away from the node). Facing the
    # outgoing pair, the first arm is the common stem.
    node: tuple
    stem: tuple
    left: tuple
    right: tuple
    distances: np.ndarray
    normal: np.ndarray


def deck_widths(index,streets,tree,paths,s,coords,normals,partners):
    """Reserve room between adjacent decks whose source widths are unknown."""
    record=streets[index][3]
    ratio=np.minimum(s/s[-1],1.-1.e-8)
    widths=np.array([road_width(record,t) for t in ratio])
    if record.get('width_rules') or max(widths)<4:
        return widths
    bridges=[(a,b) for a,b,k in split_rules(record) if k=='bridge']
    if not bridges:
        return widths
    # Look up only nearby carriageways at the same relative level. A true
    # crossing, a connecting exit or a road under the deck must not narrow it.
    for a,b in bridges:
        ids=np.flatnonzero((ratio>=a)&(ratio<=b))
        pts=shapely.points(coords[ids])
        ix,neighbours=tree.query(pts,predicate='dwithin',distance=14.)
        for j in np.unique(neighbours):
            if j==index or j in partners:
                continue
            other=streets[j][3]
            spans=[(p,q) for p,q,k in split_rules(other)
                   if k=='bridge' and layer(other,p,q)==layer(record,a,b)]
            if not spans or paths[j].length<8:
                continue
            m=ix[neighbours==j]
            line=paths[j]
            t=shapely.line_locate_point(line,pts[m])
            nearest=shapely.get_coordinates(shapely.line_interpolate_point(line,t))
            tangent=shapely.get_coordinates(shapely.line_interpolate_point(line,np.minimum(t+3.,line.length)))
            tangent-=shapely.get_coordinates(shapely.line_interpolate_point(line,np.maximum(t-3.,0.)))
            along=np.linalg.norm(tangent,axis=1)
            parallel=abs((normals[ids[m]]*tangent).sum(axis=1))<.42*along
            separation=abs(((coords[ids[m]]-nearest)*normals[ids[m]]).sum(axis=1))
            for h in np.flatnonzero(parallel & (separation>=4.4)):
                pos=t[h]/line.length
                if not any(p<=pos<=q for p,q in spans):
                    continue
                k=ids[m[h]]
                opposite=road_width(other,pos)
                available=separation[h]-.42
                nominal=road_width(record,ratio[k])
                allowed=(2*available-opposite if other.get('width_rules') else
                         2*available*nominal/(opposite+nominal))
                if allowed<nominal:
                    # Limit the rate of taper on both sides of the pinch.
                    near=s.searchsorted([s[k]-25.,s[k]+25.])
                    section=slice(*near)
                    widths[section]=np.minimum(widths[section],
                        max(.70*nominal,allowed)+.18*abs(s[section]-s[k]))
    return widths


def forks(streets,paths,spans):
    """Match only connected Y junctions. A crossing in plan is not a split."""
    from collections import defaultdict
    ends=defaultdict(list)
    for i,(_,_,xy,r) in enumerate(streets):
        if r['class'] in {'footway','path','pedestrian','steps','cycleway'}:
            continue
        for direction,end in ((1,0),(-1,-1)):
            if spans[i][end][2]!='skip':
                ends[node_key(xy[end])].append((i,direction))
    result=[]
    for node,arms in ends.items():
        if len(arms)!=3 or len({x[0] for x in arms})!=3:
            continue
        lengths=[paths[i].length for i,_ in arms]
        if min(lengths)<7 or max(lengths)>200000:
            continue
        vectors=[]
        for i,direction in arms:
            points=streets[i][2][::direction]
            v=points[1]-points[0]
            vectors.append(v/max(.001,np.linalg.norm(v)))
        # Determine the two closest headings, independently of digitisation
        # direction. Four-way intersections and right-angle T's stay separate.
        a,b,c=max(((0,1,2),(1,2,0),(2,0,1)),key=lambda t:vectors[t[0]]@vectors[t[1]])
        u,v,w=vectors[a],vectors[b],vectors[c]
        if u@v<.27 or max(u@w,v@w)>-.32:
            continue
        forward=u+v-2*w
        normal=np.array([-forward[1],forward[0]])/np.linalg.norm(forward)
        if (u-v)@normal<0:
            a,b=b,a
        left,right,stem=arms[a],arms[b],arms[c]
        # Bound each join to the local links, leaving the other end free.
        limit=min(42.,.44*min(lengths[a],lengths[b]))
        cuts=[np.arange(0.,limit,1.5),np.array([limit])]
        widths=[]
        for i,sign in (left,right):
            _,_,xy,r=streets[i]
            line=stations(xy,spans[i])
            if line is None:
                break
            s=line[0]
            d=s if sign==1 else s[-1]-s
            cuts.append(d[d<=limit])
            widths.append(road_width(r,0. if sign==1 else 1.-1.e-8))
        if len(widths)!=2:
            continue
        # Preserve *both* lines' original knots, flag and cell boundaries.
        # Each half of the fork then gets identical stations on the common edge.
        d=np.unique(np.round(np.concatenate(cuts),5))
        d=d[np.r_[True,np.diff(d)>.001]]
        def sample(arm):
            i,sign=arm
            return shapely.get_coordinates(shapely.line_interpolate_point(
                paths[i],d if sign==1 else paths[i].length-d))
        delta=sample(left)-sample(right)
        apart=np.linalg.norm(delta,axis=1)
        if (delta@normal).min()<-.1 or apart[-1]<1.:
            continue
        enough=np.flatnonzero(apart>=sum(widths)*.5)
        if len(enough):
            d=d[:enough[0]+1]
        if len(d)>1:
            result.append(Fork(node,stem,left,right,d,normal))
    return result


@dataclass
class Strip:
    s: np.ndarray
    coords: np.ndarray
    right: np.ndarray
    left: np.ndarray
    rz: np.ndarray
    lz: np.ndarray
    width: np.ndarray
    raised: np.ndarray
    selected: np.ndarray
    methods: dict
    # Side shared with the other outgoing lane, per interval. Zero is exposed.
    interior: np.ndarray


def weld(fork,strips):
    """Fan the stem into two half-width strips, then release the median.

    Work on the source roads, before selecting the triangles owned by a cell.
    This also handles a fork whose nose lies across the next tile boundary.
    """
    if any(i not in strips for i,_ in (fork.stem,fork.left,fork.right)):
        return
    stem,forward=fork.stem
    trunk=strips[stem]
    start=0 if forward==1 else -1
    d=fork.distances
    def branch(arm,side):
        i,sign=arm
        strip=strips[i]
        index=np.arange(len(d)) if sign==1 else len(strip.s)-1-np.arange(len(d))
        outer=side*sign
        if outer==1:
            edges=(strip.left,strip.right,strip.lz,strip.rz)
        else:
            edges=(strip.right,strip.left,strip.rz,strip.lz)
        return strip,index,outer,*edges
    l,li,ls,lo,le,lz,lh=branch(fork.left,1)
    r,ri,rs,ro,re,rz,rh=branch(fork.right,-1)
    arms_width=l.width[li]+r.width[ri]
    span=max(trunk.width[start],min(1.43*trunk.width[start],arms_width[0]*.82))
    # Ease the incoming strip into the same transverse line as both exits.
    run=trunk.s if forward==1 else trunk.s[-1]-trunk.s
    taper=min(.44*trunk.s[-1],20.)
    a=np.maximum(0.,1.-run/taper)
    a=a*a*(3.-2.*a)
    # Face from the stem towards the branches.
    tl,tr,tlz,trz=(trunk.right,trunk.left,trunk.rz,trunk.lz) if forward==1 else (
                    trunk.left,trunk.right,trunk.lz,trunk.rz)
    for side,edge in ((1,tl),(-1,tr)):
        rim=np.array(fork.node)+side*fork.normal*span*.5
        edge+=a[:,None]*(rim-edge[start])
    trunk.width[:]=np.linalg.norm(tl-tr,axis=1)
    # The outer verges continue smoothly. The inner edges share position
    # and height until the centre lines are far enough apart for two decks.
    fade=np.maximum(0.,1.-d/min(12.,d[-1]))
    fade=fade*fade*(3.-2.*fade)
    lo[li]+=fade[:,None]*(tl[start]-lo[li[0]])
    ro[ri]+=fade[:,None]*(tr[start]-ro[ri[0]])
    lz[li]+=fade*(tlz[start]-lz[li[0]])
    rz[ri]+=fade*(trz[start]-rz[ri[0]])
    fraction=r.width[ri]/arms_width
    seam=ro[ri]+fraction[:,None]*(lo[li]-ro[ri])
    edge_z=rz[ri]+fraction*(lz[li]-rz[ri])
    for strip,idx,side,outer,inner,inside_z in ((l,li,ls,lo,le,lh),(r,ri,rs,ro,re,rh)):
        inner[idx]=seam
        inside_z[idx]=edge_z
        strip.width[idx]=np.linalg.norm(outer[idx]-seam,axis=1)
        strip.interior[np.minimum(idx[:-1],idx[1:])]=-side
        strip.coords[idx]=(outer[idx]+seam)*.5


def network(streets):
    """Build shared endpoint constraints, separating stacked decks at crossings.

    The grade envelope extends through short links to the adjoining segment.
    Keep it local enough that the padded source query covers both sides of
    a streaming-cell boundary.
    """
    import heapq
    from collections import defaultdict
    paths=[shapely.LineString(xy) for _,_,xy,_ in streets]
    tree=shapely.STRtree(paths)
    graph=defaultdict(list)
    nodes={}
    junctions={}
    constraints=defaultdict(list)
    lower=defaultdict(list)
    spans=[split_rules(r) for _,_,_,r in streets]
    for i,(_,_,xy,r) in enumerate(streets):
        g=paths[i]
        a,b=node_key(xy[0]),node_key(xy[-1])
        if not any(t=='skip' for _,_,t in spans[i]):
            graph[a].append((b,g.length))
            graph[b].append((a,g.length))
        if not any(t=='bridge' for _,_,t in spans[i]) or g.length<1:
            continue
        foot=r['class'] in {'footway','steps','path','pedestrian','cycleway'}
        for start,end,kind in spans[i]:
            if kind!='bridge' or (end-start)*g.length<8:
                continue
            lift=crossing_height(layer(r,start,end),foot)
            if start==0:
                junctions[a]=max(junctions.get(a,0.),lift)
            if end==1:
                junctions[b]=max(junctions.get(b,0.),lift)
        for j in tree.query(g,predicate='crosses'):
            h=paths[j]
            other=streets[j][3]
            for pt in shapely.get_parts(g.intersection(h)):
                if pt.geom_type!='Point' or h.length<1:
                    continue
                dist=g.project(pt)
                frac=h.project(pt,normalized=True)
                first=next((v for v in spans[i] if v[0]<=dist/g.length<v[1]),None)
                second=next((v for v in spans[j] if v[0]<=frac<v[1]),None)
                if not first or first[2]!='bridge' or not second or second[2]=='skip':
                    continue
                stacked=second[2]=='bridge'
                if stacked and layer(r,*first[:2])<=layer(other,*second[:2]):
                    continue
                lift=11.65 if stacked else (4.8 if foot else 5.65)
                margin=WIDTH[other['class']]*.5+3.
                constraints[r['id']].append((dist,lift,margin))
                lower[other['id']].append((frac*h.length,WIDTH[r['class']]*.5+3.,
                                           6. if stacked else .55))
                for key,run in ((a,dist),(b,g.length-dist)):
                    need=lift-.135*max(0.,run-margin)
                    if need>0:
                        nodes[key]=max(nodes.get(key,0.),need)
    # A dead end has no adjoining ramp. Return the deck to the bank
    # there unless a nearby crossing specifically requires clearance.
    for key,lift in junctions.items():
        if len(graph[key])>1:
            nodes[key]=max(nodes.get(key,0.),lift)
    queue=[(-v,k) for k,v in nodes.items()]
    heapq.heapify(queue)
    while queue:
        cost,key=heapq.heappop(queue)
        if -cost<nodes[key]:
            continue
        for other,length in graph[key]:
            remaining=-cost-.135*length
            if remaining>nodes.get(other,0.):
                nodes[other]=remaining
                heapq.heappush(queue,(-remaining,other))
    return nodes,constraints,lower,tree,paths,forks(streets,paths,spans)


class Roads(Source):
    @lru_cache(maxsize=4)
    def streets(self,n,e):
        path=self.cache/'sources'/f'streets_{n}_{e}.json'
        if not path.exists():
            save_json(path,list(fetch(self.bounds((n,e),SIDE*2.5+140),self.scene['overture_release'])))
        rows=[]
        for r in json.loads(path.read_text()):
            xy=np.column_stack(self.origin.local(*np.asarray(r.pop('xy')).T))
            rows.append((xy.min(axis=0),xy.max(axis=0),xy,r))
        return rows,network(rows)

    @lru_cache(maxsize=12)
    def deck_returns(self,i,j):
        # Keep only sparse deck returns hot. This also reuses the point
        # worker's downloaded COPC levels, without reading a second file format.
        path=self.cache/'sources'/f'decks_{i}_{j}.npy'
        if path.exists():
            return np.load(path,allow_pickle=False)
        data,source=self.survey_km(i,j,deck_only=True)
        hits=data['pos'][data['cls']==17][:,[1,0,2]]
        if source:
            atomic(path,lambda f:np.save(f,hits,allow_pickle=False))
        return hits

    def observe(self,xy,s,a,b,width):
        if not self.measured:
            return []
        sel=(s>=a-.001)&(s<=b+.001)
        span=shapely.LineString(xy[sel])
        if span.length<8:
            return []
        from terrain import METRES
        x,y=np.asarray(xy[sel]).T
        u,v=self.forward.transform(self.origin.lon+x/self.origin.lon_scale,self.origin.lat+y/METRES)
        chunks=[]
        cells={(floor(e/1000),floor(n/1000)) for e,n in zip(u,v)}
        for i,j in sorted(cells):
            try:
                pts=self.deck_returns(i,j)
            except Exception as exc:
                print('[OpenScene] Bridge elevation fallback',i,j,str(exc)[:105],flush=True)
                continue
            if len(pts):
                points=shapely.points(pts[:,:2])
                inside=shapely.dwithin(points,span,width*.45)
                if inside.any():
                    along=shapely.line_locate_point(span,points[inside])+a
                    chunks.append(np.column_stack((along,pts[inside,2])))
        return np.concatenate(chunks) if chunks else []

    def build(self,key):
        centre=np.array(key[::-1])*SIDE
        anchor=tuple((v+2)//5*5 for v in key)
        surface=self.surface()
        vertices=[]
        records=[]
        streets,(connections,constraints,below,tree,paths,junctions)=self.streets(*anchor)
        active=[f for f in junctions if np.abs(f.node-centre).max()<=SIDE/2+60.]
        joins={}
        partners={}
        for f in active:
            joins.setdefault(f.stem[0],[]).append((f.stem[1],np.array([0.])))
            for idx,sign in (f.left,f.right):
                joins.setdefault(idx,[]).append((sign,f.distances))
                partners.setdefault(idx,set()).add(f.left[0] if idx==f.right[0] else f.right[0])
        strips={}
        for idx,(low,high,xy,r) in enumerate(streets):
            if idx not in joins and ((low>=centre+SIDE/2).any() or (high<centre-SIDE/2).any()):
                continue
            cls=r['class']
            foot=cls in {'footway','steps','path','pedestrian','cycleway'}
            ranges=split_rules(r)
            if foot and not any(k=='bridge' for _,_,k in ranges):
                continue
            line=stations(xy,ranges,joins.get(idx,()))
            if line is None:
                continue
            s,coords,normals=line
            owner=np.floor((coords[:-1]+coords[1:])/(2*SIDE)+.5).astype(int)
            selected=np.all(owner==key[::-1],axis=1)
            if not selected.any() and idx not in joins:
                continue
            # A bridge crossing a cell is graded once along its original line.
            # Only request terrain near this cell and spans that can affect it.
            total=s[-1]
            head=connections.get(node_key(xy[0]),0.)
            tail=connections.get(node_key(xy[-1]),0.)
            width=deck_widths(idx,streets,tree,paths,s,coords,normals,partners.get(idx,()))
            def heights(points):
                return np.array([surface.height(float(e),float(n)) for e,n in points])
            offset=normals*(width[:,None]*.5)
            right,left=coords-offset,coords+offset
            ids=np.flatnonzero(selected)
            used=np.unique(np.r_[ids,ids+1])
            for sign,extra in joins.get(idx,()):
                used=np.union1d(used,np.arange(len(extra)) if sign==1 else
                                      len(s)-1-np.arange(len(extra)))
            z=np.full(len(s),-np.inf)
            methods={}
            for i,(p,q,kind) in enumerate(ranges):
                if kind!='bridge' or (q-p)*total<1:
                    continue
                a,b=p*total,q*total
                if b+75<s[used[0]] or a-75>s[used[-1]]:
                    continue
                limits=(ranges[i-1][0]*total if i and ranges[i-1][2]=='ground' else a,
                        ranges[i+1][1]*total if i+1<len(ranges) and ranges[i+1][2]=='ground' else b)
                part=(s>=a-85)&(s<=b+85)
                if ((s>=a-.001)&(s<=b+.001)).sum()<2:
                    continue
                level=layer(r,p,q)
                hits=self.observe(coords,s,a,b,float(np.interp((a+b)*.5,s,width)))
                ground=heights(coords[part])
                end_lifts=(head if a<=80 and limits[0]==0 else 0.,
                           tail if total-b<=80 and limits[1]==total else 0.)
                profile,method=elevation_profile(s[part],ground,a,b,limits,level,foot,hits,end_lifts)
                z[part]=np.maximum(z[part],np.where(profile>ground+.03,profile,-np.inf))
                methods[i]=(method,len(hits),level)
            rz,lz=np.zeros(len(s)),np.zeros(len(s))
            rz[used]=heights(right[used])
            lz[used]=heights(left[used])
            above=constraints.get(r['id'],())
            under=below.get(r['id'],())
            if head or tail or above or under:
                # Bring adjoining ground segments up to the exact same deck
                # height, including junctions split into several link roads.
                base=heights(coords[used])
                h=np.maximum(z[used]-base,0.)
                d=s[used]
                h=np.maximum(h,np.maximum(head-.135*d,tail-.135*(total-d)))
                for station,clearance,margin in above:
                    h=np.maximum(h,clearance-.135*np.maximum(0.,abs(d-station)-margin))
                for station,margin,limit in under:
                    h=np.minimum(h,limit+.135*np.maximum(0.,abs(d-station)-margin))
                h=np.minimum(h,np.minimum(head+.135*d,tail+.135*(total-d)))
                h[d==0]=head
                h[d==total]=tail
                z[used]=np.where(h>.03,base+h,-np.inf)
            raised=np.isfinite(z)
            z=np.maximum(z,np.maximum(rz,lz)+.035)
            rz=np.where(raised,z,rz+.075)
            lz=np.where(raised,z,lz+.075)
            strips[idx]=Strip(s,coords,right,left,rz,lz,width,raised,selected,methods,
                              np.zeros(len(selected),dtype=np.int8))
        for f in active:
            weld(f,strips)
        for idx,strip in strips.items():
            r=streets[idx][3]
            cls=r['class']
            foot=cls in {'footway','steps','path','pedestrian','cycleway'}
            ranges=split_rules(r)
            above=constraints.get(r['id'],())
            under=below.get(r['id'],())
            s,coords,right,left=strip.s,strip.coords,strip.right,strip.left
            rz,lz,width=strip.rz,strip.lz,strip.width
            raised,selected,methods=strip.raised,strip.selected,strip.methods
            total=s[-1]
            mid=(s[1:]+s[:-1])*.5/total
            for i,(a,b,kind) in enumerate(ranges):
                if kind=='skip' or (foot and kind!='bridge' and not raised.any()) or (
                        kind=='bridge' and (b-a)*total<1):
                    continue
                mask=selected&(mid>=a)&(mid<b)
                if not mask.any():
                    continue
                method,hits,level=methods.get(i,('terrain',0,0))
                # Separate disjoint runs when a winding line re-enters the tile.
                for start,stop in np.flatnonzero(np.diff(np.r_[False,mask,False])).reshape(-1,2):
                    ix=slice(start,stop+1)
                    source='approach' if kind=='ground' and raised[ix].any() else method
                    records.append(dict(id=r['id'],road_class=cls,width=round(float(width[ix].mean()),2),
                        bridge=kind=='bridge',level=level,elevation=source,deck_hits=hits,
                        split_intervals=int(np.count_nonzero(strip.interior[start:stop])),
                        crossing_constraints=len(above)+len(under),
                        xy=np.round(coords[ix],3).tolist(),
                        z=np.round((rz[ix]+lz[ix])*.5,3).tolist()))
                    for j in range(start,stop):
                        elevated=bool(raised[j] or raised[j+1])
                        if foot and not elevated and kind!='bridge':
                            continue
                        pier=False
                        shared=int(strip.interior[j])
                        if kind=='bridge' and not shared and width[j]>=3 and int(s[j]/45)!=int(s[j+1]/45):
                            # Do not place a support in another carriageway.
                            pt=shapely.Point(coords[j])
                            pier=not any(streets[m][3]['id']!=r['id'] and
                                paths[m].distance(pt)<WIDTH[streets[m][3]['class']]*.5+1.6
                                for m in tree.query(pt,predicate='dwithin',distance=8))
                        segment(vertices,centre,coords,s,right,left,rz,lz,width,j,
                                elevated,kind=='bridge',surface,pier,shared)
        if len(vertices)>MAX_VERTICES:
            raise ValueError(f'Road geometry exceeds budget for {key}')
        data=np.asarray(vertices,dtype='<f4').reshape(-1,7)
        if not np.isfinite(data).all():
            raise ValueError('Non-finite road vertices')
        path=self.cache/('%d_%d.roads'%key)
        def write(f):
            f.write(HEADER.pack(b'XRD1',*key,len(data)))
            data.tofile(f)
        save_json(path.with_suffix('.roads.json'),dict(roads=records,frame='east, north, up in local metres',
                  release=self.scene['overture_release'],credit='Overture Maps Foundation, OpenStreetMap contributors'))
        atomic(path,write)


def segment(out,centre,coords,s,right,left,rz,lz,width,j,elevated,bridge,surface,pier,shared=0):
    # Winding is CCW in east/north, hence clockwise after the Unreal axis swap.
    def quad(a,b,c,d):
        out.extend((a,b,c,a,c,d))

    def vertex(k,side,kind,down=0.,inset=0.):
        xy=(left if side>0 else right)[k]
        if inset:
            xy=xy+(coords[k]-xy)*(inset*2/width[k])
        z=(lz if side>0 else rz)[k]
        if shared and kind in (1,2):
            # One lane per half of the fork. Show a dashed divider instead
            # of two solid edge stripes down the middle of a continuous deck.
            # A very wide split can exceed the normal half-width limit of
            # the material UV channel. Keep the actual verge in world space.
            half=min(15.,width[k])
            cross=0. if side==shared else side*half
            return (xy[1]-centre[1],xy[0]-centre[0],z,cross,s[k],half,kind)
        return (xy[1]-centre[1],xy[0]-centre[0],z-down,side*(width[k]*.5-inset),s[k],width[k]*.5,kind)

    def plane(kind,depth=0.):
        return [vertex(k,side,kind,depth) for k,side in ((j,-1),(j+1,-1),(j+1,1),(j,1))]

    quad(*plane(2 if elevated or bridge else 1))
    if not elevated:
        return
    thick=.65
    top=plane(3)
    bottom=plane(3,thick)
    quad(*reversed(bottom))
    for side,a,b in ((-1,0,1),(1,2,3)):
        if side==shared:
            continue
        quad(bottom[a],bottom[b],top[b],top[a])
    if not bridge:
        return
    # Raised concrete parapets on both sides. The opening under the deck
    # stays clear except for individually grounded piers on longer spans.
    for side in (-1,1):
        if side==shared:
            continue
        a,b=(j,j+1) if side<0 else (j+1,j)
        h=.72 if width[j]>=4 else .54
        o1,o2=vertex(a,side,4,-h),vertex(b,side,4,-h)
        i1,i2=vertex(a,side,4,-h,.16),vertex(b,side,4,-h,.16)
        quad(vertex(a,side,4),vertex(b,side,4),o2,o1)
        quad(o1,o2,i2,i1)
        quad(i1,i2,vertex(b,side,4,0,.16),vertex(a,side,4,0,.16))
    if not pier:
        return
    x,y=coords[j]
    foot=surface.height(float(x),float(y))-.65
    head=(lz[j]+rz[j])*.5-thick
    if head-foot<2:
        return
    radius=min(.79,.24+.048*width[j])
    def corner(i,z):
        dx,dy=((-1,-1),(1,-1),(1,1),(-1,1))[i%4]
        return (y-centre[1]+dy*radius,x-centre[0]+dx*radius,z,0.,0.,1.,3)
    for k in range(4):
        quad(corner(k,foot),corner(k+1,foot),corner(k+1,head),corner(k,head))
