"""Seeded modest warehouse variants. Geometry is never imported by target policies."""
import json
import random
from pathlib import Path

FAMILIES=('aisles','staggered','alcoves','rooms')

def generate(family,seed):
    if family not in FAMILIES: raise ValueError('Unknown warehouse family')
    rng=random.Random(seed)
    boxes=[[-5.,0.,.15,8.,1.],[5.,0.,.15,8.,1.],
           [0.,-4.,10.,.15,1.],[0.,4.,10.,.15,1.]]
    if family=='aisles':
        for x in (-2.,0.,2.):
            boxes.append([x+rng.uniform(-.2,.2),rng.uniform(-.45,.45),
                          rng.uniform(.65,.9),rng.uniform(2.4,4.2),1.])
    elif family=='staggered':
        for i,x in enumerate((-2.7,-.9,.9,2.7)):
            boxes.append([x+rng.uniform(-.1,.1),(-1 if i%2 else 1)*rng.uniform(.65,1.1),
                          rng.uniform(.6,.85),rng.uniform(1.8,2.8),1.])
    elif family=='alcoves':
        for x in (-2.1,2.1):
            for y in (-1.15,1.15):
                boxes.append([x+rng.uniform(-.15,.15),y+rng.uniform(-.15,.15),
                              rng.uniform(2.1,2.7),.65,1.])
    else:
        # Four connected rooms, with doors in both halves of each partition.
        vertical_middle=rng.uniform(2.4,3.0)
        horizontal_middle=rng.uniform(2.4,3.0)
        boxes.extend([[0.,0.,.18,vertical_middle,1.],
                      [0.,-3.45,.18,1.0,1.],[0.,3.45,.18,1.0,1.],
                      [0.,0.,horizontal_middle,.18,1.],
                      [-4.,0.,1.85,.18,1.],[4.,0.,1.85,.18,1.]])
        # Sealed upper-right storage closet: intentionally unreachable from spawn.
        # The evaluator excludes its free cells; policies do not receive this fact.
        cx=rng.uniform(3.2,3.5); cy=rng.uniform(2.2,2.5)
        boxes.extend([[cx,(cy+4)/2,.15,4-cy,1.],[(cx+5)/2,cy,5-cx,.15,1.]])
    return dict(schema_version=1,family=family,layout_seed=int(seed),
                description='Original seeded 10 x 8 m warehouse variant.',
                spawn_world=[-4.,-3.,0.],bounds_world=[-5.,-4.,5.,4.],
                boxes=boxes,obstacle_slots=[])

def verify_splits(config):
    phases=('train','validation','test')
    for i,a in enumerate(phases):
        for b in phases[i+1:]:
            if set(config[a]['families'])&set(config[b]['families']):
                raise ValueError('Layout families overlap between splits')
            if set(config[a]['layout_seeds'])&set(config[b]['layout_seeds']):
                raise ValueError('Layout generation seeds overlap between splits')
    return True

def save(family,seed,path):
    layout=generate(family,seed)
    Path(path).write_text(json.dumps(layout,indent=2))
    return layout
