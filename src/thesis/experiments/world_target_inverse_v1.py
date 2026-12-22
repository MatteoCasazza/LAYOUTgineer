"""Opt-in inversion, exact function bodies qualified by offline_world_inverse_v1.
The historical decoder and offline study remain unchanged.
"""
import copy,json,math
from unittest.mock import patch
from thesis.experiments import fixed_reach_layout_v1 as D
VERSION='world_target_sequential_inverse_v1'

def inverse_point(region,point):
 """Inverse of the current area/vertical quantiles, no snap or iterative optimizer."""
 x,y=point;prefix=0.;examined=[]
 for i,p in enumerate(region['pieces']):
  if p['left']<=x<=p['right']:
   lo,hi=D.curved.val(p['low'],x),D.curved.val(p['high'],x)
   if hi>lo and lo<=y<hi:
    area,error=D.curved.integral(p['low'],p['high'],p['left'],x)
    u=float((prefix+area)/region['area']);v=float((y-lo)/(hi-lo))
    item=dict(piece=i,u=u,v=v,partial_area_error_m2=error)
    examined.append(item)
    if 0<=u<1 and 0<=v<1:
     output,selection=D.curved.choose(region,u,v)
     item.update(roundtrip_XY_m=math.dist(output,point),selection=selection)
     if item['roundtrip_XY_m']<=1e-8:return (u,v),examined
    if len(examined)>=32:break
  prefix+=p['area']
 raise ValueError('point_not_represented_or_numeric_boundary:'+json.dumps(examined))

def inverse_layout(raw,desired):
 output=copy.deepcopy(raw);proposals=[]
 for j,n in enumerate(D.SOURCES):
  frame=D.old.frame(n,desired)
  current=D.old.previous.prior.wrap(frame[2]+2*math.pi*raw['genes'][3*j+2]-math.pi)
  output['genes'][3*j+2]=raw['genes'][3*j+2] if current==desired[n]['yaw'] else float(((desired[n]['yaw']-frame[2]+math.pi)%(2*math.pi))/(2*math.pi))
 original=D.curved.choose
 def choose(region,u,v):
  j=len(proposals);n=D.SOURCES[j]
  # inverse_point uses original choose; avoid recursive interception.
  with patch.object(D.curved,'choose',original):
   original_point,original_selection=original(region,u,v)
   if original_point==(desired[n]['x'],desired[n]['y']):q=(u,v);attempts=[dict(method='original_genes_exact_world_match',selection=original_selection)]
   else:q,attempts=inverse_point(region,(desired[n]['x'],desired[n]['y']))
  output['genes'][3*j:3*j+2]=q
  proposals.append(dict(resource=n,genes=output['genes'][3*j:3*j+3],inverse_candidates=attempts))
  return original(region,*q)
 with patch.object(D.curved,'choose',choose):decoded=D.decode(output,'random','offline_inverse_construction')
 if decoded['category']!='constructed' or len(proposals)!=7:raise ValueError('inverse_construction_failed:'+str(decoded.get('failure')))
 return output,decoded,proposals
