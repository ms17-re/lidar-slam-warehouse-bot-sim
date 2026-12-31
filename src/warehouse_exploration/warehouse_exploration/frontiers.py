"""Frontiers/features from the OBSERVED grid only; no simulator imports."""
import hashlib
import heapq
import math
from dataclasses import dataclass
import numpy as np
from scipy import ndimage

FEATURES = ('travel_m','frontier_m','unknown_gain_m2','clearance_m','turn_rad',
            'recent_failures','recent_visits','observed_known_fraction',
            'elapsed_fraction','linear_speed_m_s')

@dataclass
class Grid:
    cells: np.ndarray
    resolution: float
    origin: tuple

    def world(self,row,col):
        x,y=(col+.5)*self.resolution,(row+.5)*self.resolution
        ox,oy,a=self.origin
        return ox+math.cos(a)*x-math.sin(a)*y,oy+math.sin(a)*x+math.cos(a)*y

    def index(self,x,y):
        ox,oy,a=self.origin
        dx,dy=x-ox,y-oy
        return (math.floor((-math.sin(a)*dx+math.cos(a)*dy)/self.resolution),
                math.floor((math.cos(a)*dx+math.sin(a)*dy)/self.resolution))

    def fingerprint(self):
        return hashlib.sha256(self.cells.tobytes()+str((self.resolution,self.origin)).encode()).hexdigest()

def frontier_mask(cells):
    unknown=np.pad(cells<0,1,constant_values=True)
    adjacent=(unknown[:-2,1:-1]|unknown[2:,1:-1]|unknown[1:-1,:-2]|unknown[1:-1,2:])
    return (cells>=0)&(cells<=25)&adjacent

def travel_distances(safe,start,resolution):
    """8-connected Dijkstra, with no diagonal corner cutting."""
    distances=np.full(safe.shape,np.inf)
    r,c=start
    if not (0<=r<safe.shape[0] and 0<=c<safe.shape[1] and safe[r,c]):
        return distances
    distances[r,c]=0.
    heap=[(0.,r,c)]
    while heap:
        d,r,c=heapq.heappop(heap)
        if d>distances[r,c]: continue
        for dr,dc in ((-1,0),(1,0),(0,-1),(0,1),(-1,-1),(-1,1),(1,-1),(1,1)):
            rr,cc=r+dr,c+dc
            if not (0<=rr<safe.shape[0] and 0<=cc<safe.shape[1] and safe[rr,cc]): continue
            if dr and dc and not (safe[r,cc] and safe[rr,c]): continue
            nd=d+resolution*(math.sqrt(2) if dr and dc else 1)
            if nd<distances[rr,cc]:
                distances[rr,cc]=nd
                heapq.heappush(heap,(nd,rr,cc))
    return distances

def target_key(x,y):
    return f'{round(x/.5)}:{round(y/.5)}'

def candidates(grid,pose,elapsed,speed,history,config):
    """Safe reachable approach poses behind observed frontier clusters."""
    free=(grid.cells>=0)&(grid.cells<=25)
    clearance=ndimage.distance_transform_edt(np.pad(free,1))[1:-1,1:-1]*grid.resolution
    safe=free&(clearance>=config['approach_clearance_m'])
    distances=travel_distances(safe,grid.index(*pose[:2]),grid.resolution)
    reachable=np.isfinite(distances)
    if not reachable.any(): return [],'no_safe_robot_cell'
    offset,indices=ndimage.distance_transform_edt(~reachable,return_indices=True)
    labels,count=ndimage.label(frontier_mask(grid.cells),np.ones((3,3),dtype=bool))
    groups=sorted(((int((labels==i).sum()),i) for i in range(1,count+1)),reverse=True)
    result=[]; seen=set()
    for size,identifier in groups:
        if size<config['minimum_cluster_cells']: continue
        points=np.argwhere(labels==identifier)
        order=np.argsort(np.sum((points-points.mean(axis=0))**2,axis=1),kind='stable')
        chosen=None
        for j in order:
            fr,fc=points[j]; r,c=int(indices[0,fr,fc]),int(indices[1,fr,fc])
            if offset[fr,fc]*grid.resolution<=config['maximum_approach_offset_m'] and distances[r,c]>=.35:
                chosen=(r,c,fr,fc); break
        if chosen is None: continue
        r,c,fr,fc=chosen
        x,y=grid.world(r,c); key=target_key(x,y)
        if key in seen: continue
        seen.add(key)
        recent=[h for h in history if elapsed-h['elapsed_s']<config['failure_memory_s'] and
                math.hypot(h['pose'][0]-x,h['pose'][1]-y)<config['memory_radius_m']]
        failures=sum(h['outcome']!='succeeded' for h in recent)
        visits=sum(h['outcome']=='succeeded' for h in recent)
        if any(elapsed-h['elapsed_s']<(config['failure_cooldown_s'] if h['outcome']!='succeeded'
                   else config['visit_cooldown_s']) for h in recent): continue
        gx,gy=grid.world(fr,fc); heading=math.atan2(gy-y,gx-x)
        turn=abs(math.atan2(math.sin(heading-pose[2]),math.cos(heading-pose[2])))
        radius=int(math.ceil(config['gain_radius_m']/grid.resolution))
        local=np.pad(grid.cells<0,radius,constant_values=True)[r:r+2*radius+1,c:c+2*radius+1]
        yy,xx=np.ogrid[-radius:radius+1,-radius:radius+1]
        gain=float((local&((xx*xx+yy*yy)*grid.resolution**2<=config['gain_radius_m']**2)).sum())*grid.resolution**2
        features=[float(distances[r,c]),size*grid.resolution,gain,float(clearance[r,c]),turn,
                  float(failures),float(visits),float((grid.cells>=0).mean()),
                  min(1.,elapsed/config['budget_s']),abs(float(speed))]
        result.append(dict(id=key,pose=[x,y,heading],frontier_cells=size,features=features))
        if len(result)>=config['maximum_candidates']: break
    return sorted(result,key=lambda c:(c['pose'][0],c['pose'][1])),'candidates' if result else 'no_reachable_frontier'

def choose(items,mask,policy):
    valid=[i for i,v in enumerate(mask) if v]
    if not valid: return None
    def score(i):
        d,size,gain,clearance,turn,failures,visits,*_=items[i]['features']
        return -d if policy=='nearest' else gain+.4*size-.8*d-.3*turn-2*failures-visits
    return max(valid,key=lambda i:(score(i),items[i]['id']))
