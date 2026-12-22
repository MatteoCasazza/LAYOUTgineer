"""Case2 pilot_v2 proposal: full-domain containment map + explicit rejection.
Pure geometry only. Does not certify reachability, collisions, or cycle feasibility.
"""
import hashlib,math,random
from thesis.experiments import case2_pilot_v1 as v1
from thesis.benchmarks.case2_candidate import RESOURCES,PlanarPose
from thesis.benchmarks.case2_domain import _world_corners

VERSION='case2_containment_rejection_v2'

def translation_intervals(name,yaw,definition):
 boxes=dict(definition.footprints)[name]
 vertices=[p for box in boxes for p in _world_corners(PlanarPose(0.,0.,yaw),box)]
 x0,x1,y0,y1=definition.table_bounds
 return (max(x0,x0-min(p[0] for p in vertices)),min(x1,x1-max(p[0] for p in vertices)),
         max(y0,y0-min(p[1] for p in vertices)),min(y1,y1-max(p[1] for p in vertices)))

def decode(genes,order,definition):
 """Same 30 normalized genes for Random/GA/VLM; no repair or hidden draw."""
 if len(genes)!=3*len(RESOURCES) or any(type(u) not in (float,int) or not math.isfinite(u) or not 0<=u<1 for u in genes):
  raise ValueError('normalized_genes_require_30_finite_values_in_[0,1)')
 c=v1.nominal();c['schedule']['actions']=v1.actions(order,definition)
 for i,name in enumerate(RESOURCES):
  ux,uy,ua=genes[3*i:3*i+3];yaw=ua*2*math.pi-math.pi
  x0,x1,y0,y1=translation_intervals(name,yaw,definition)
  if x0>x1 or y0>y1:raise ValueError('yaw_has_no_contained_translation:'+name)
  c['layout'][name]={'x':x0+ux*(x1-x0),'y':y0+uy*(y1-y0),'yaw':yaw}
 return c

def propose(seed,raw_index,definition):
 if type(seed) is not int or type(raw_index) is not int or raw_index<0:raise ValueError('seed_raw_index')
 rng=random.Random(int(hashlib.sha256(f'{VERSION}:{seed}:{raw_index}'.encode()).hexdigest(),16))
 genes=[rng.random() for _ in range(3*len(RESOURCES))];orders=v1.orders(definition)
 order=orders[rng.randrange(len(orders))]
 return genes,decode(genes,order,definition)
