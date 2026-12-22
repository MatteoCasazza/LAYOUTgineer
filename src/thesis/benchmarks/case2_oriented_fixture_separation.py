"""Fail-closed oriented bounds certificate for empty mesh/fixture queries only.
No collision engine, exemption, contact allowance, or new physical tolerance.
"""
import math
import numpy as np

def certificate(mesh,mesh_world,fixture,fixture_world,*,margins_m,numerical_tolerance_m):
 result={'version':'case2_empty_query_oriented_fixture_v1','qualified':False,'components':[]}
 if mesh.get('geometry',{}).get('kind')!='mesh' or fixture.get('geometry',{}).get('kind')!='fixture_compound':
  return {**result,'reason':'unsupported_geometry'}
 try:
  a=np.asarray(mesh_world,dtype=float);b=np.asarray(fixture_world,dtype=float)
  bounds=np.asarray(mesh['local_mesh_bounds_m'],dtype=float)
  margins=tuple(float(x) for x in margins_m);tol=float(numerical_tolerance_m)
  if len(margins)!=2 or any(not math.isfinite(x) or x<0 for x in (*margins,tol)):raise ValueError('invalid_margin')
  if bounds.shape!=(2,3) or not np.isfinite(bounds).all() or np.any(bounds[1]<bounds[0]):raise ValueError('invalid_bounds')
  for t in (a,b):
   if t.shape!=(4,4) or not np.isfinite(t).all() or not np.array_equal(t[3],[0,0,0,1]):raise ValueError('invalid_transform')
   if not np.allclose(t[:3,:3].T@t[:3,:3],np.eye(3),atol=1e-12,rtol=0) or abs(np.linalg.det(t[:3,:3])-1)>1e-12:raise ValueError('nonrigid_transform')
   if np.max(np.abs(t[[0,1],2]))>1e-12 or np.max(np.abs(t[2,[0,1]]))>1e-12 or abs(t[2,2]-1)>1e-12:raise ValueError('non_yaw_pose')
  center=a[:3,:3]@((bounds[0]+bounds[1])/2)+a[:3,3];half=(bounds[1]-bounds[0])/2
  axes=[a[:3,i] for i in range(3)]+[b[:3,i] for i in range(2)]
  clearance=sum(margins)+tol;boxes=fixture['geometry']['boxes']
  if not boxes:raise ValueError('empty_fixture')
  for box in boxes:
   dims=np.asarray(box['dimensions_m'],dtype=float);local=np.asarray(box['center_fixture_m'],dtype=float)
   if dims.shape!=(3,) or local.shape!=(3,) or not np.isfinite(dims).all() or not np.isfinite(local).all() or np.any(dims<=0):raise ValueError('invalid_box')
   other=b[:3,:3]@local+b[:3,3];gaps=[]
   for axis in axes:
    ra=float(np.abs(a[:3,:3].T@axis)@half);rb=float(np.abs(b[:3,:3].T@axis)@(dims/2))
    gaps.append(float(abs((other-center)@axis)-ra-rb))
   gap=max(gaps);result['components'].append({'name':box['name'],'separating_axis_gap_m':gap})
   if gap<=clearance:return {**result,'reason':'separation_not_proven_beyond_margins','required_clearance_m':clearance}
  return {**result,'qualified':True,'reason':'all_oriented_containers_separated','margins_m':list(margins),'numerical_tolerance_m':tol,'required_clearance_m':clearance}
 except (ValueError,KeyError,TypeError,IndexError) as exc:
  return {**result,'reason':'unsupported_or_invalid_inputs','detail':str(exc)}
