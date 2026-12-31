"""EVALUATION ONLY: coverage on a fixed truth grid; never used by target policies."""
import math
import numpy as np
from scipy import ndimage

class Coverage:
    def __init__(self,layout,resolution=.1,robot_radius=.25):
        self.resolution=resolution
        self.bounds=layout['bounds_world']
        x0,y0,x1,y1=self.bounds
        self.x=x0+(np.arange(round((x1-x0)/resolution))+.5)*resolution
        self.y=y0+(np.arange(round((y1-y0)/resolution))+.5)*resolution
        xx,yy=np.meshgrid(self.x,self.y)
        occupied=np.zeros(xx.shape,dtype=bool)
        for bx,by,w,d,_ in layout['boxes']:
            occupied|=(np.abs(xx-bx)<=w/2)&(np.abs(yy-by)<=d/2)
        free=~occupied
        clearance=ndimage.distance_transform_edt(np.pad(free,1))[1:-1,1:-1]*resolution
        center_free=free&(clearance>=robot_radius)
        labels,_=ndimage.label(center_free,ndimage.generate_binary_structure(2,1))
        sx,sy,_=layout['spawn_world']
        r,c=math.floor((sy-y0)/resolution),math.floor((sx-x0)/resolution)
        component=labels[r,c]
        if not component: raise ValueError('Spawn is not robot-clearance reachable')
        self.reachable=labels==component
        self.unreachable=center_free&~self.reachable
        self.occupied=occupied
        self.observed=np.zeros(xx.shape,dtype=bool)
        self.world_x,self.world_y=xx,yy

    def update(self,grid,map_origin_world):
        ox,oy,a=map_origin_world
        dx,dy=self.world_x-ox,self.world_y-oy
        mx,my=math.cos(a)*dx+math.sin(a)*dy,-math.sin(a)*dx+math.cos(a)*dy
        gx,gy,ga=grid.origin
        xx,yy=mx-gx,my-gy
        cc=np.floor((math.cos(ga)*xx+math.sin(ga)*yy)/grid.resolution).astype(int)
        rr=np.floor((-math.sin(ga)*xx+math.cos(ga)*yy)/grid.resolution).astype(int)
        inside=(rr>=0)&(rr<grid.cells.shape[0])&(cc>=0)&(cc<grid.cells.shape[1])
        seen=np.zeros(self.reachable.shape,dtype=bool)
        values=grid.cells[rr[inside],cc[inside]]
        seen[inside]=(values>=0)&(values<=25)
        self.observed|=seen&self.reachable
        return float(self.observed.sum()/self.reachable.sum())

    def summary(self):
        return dict(evaluation_grid_resolution_m=self.resolution,
                    reachable_cells=int(self.reachable.sum()),
                    unreachable_center_free_cells=int(self.unreachable.sum()),
                    reachable_area_m2=float(self.reachable.sum()*self.resolution**2))
