"""Actual evaluator initial state, fixed TinyRenderer cameras, no annotations."""
import copy, hashlib, importlib.metadata, io, platform
from pathlib import Path
VERSION="case2_initial_scene_clean_v1"
CAMERAS=[{"eye":[2.3,-2.6,2.5],"target":[0.,0.,.8],"up":[0.,0.,1.]},
         {"eye":[0.,0.,3.6],"target":[0.,0.,.7],"up":[0.,1.,0.]}]

def render():
 import numpy as np
 import pybullet as p
 from PIL import Image
 from thesis.experiments import case2_pilot_v1 as model
 from thesis.benchmarks.case2_cycle_general_pybullet import GeneralCycleSession
 from thesis.benchmarks.case2_cycle_candidate import validate,fingerprint
 from thesis.benchmarks.case2_edge_budget import EdgeCycleBudget
 from thesis.benchmarks.case2_cycle_v2 import CycleBudget
 from base_pose_audit_v1 import check_bases,world_frames
 if p.isConnected():raise RuntimeError("render requires an isolated DIRECT process")
 candidate=model.nominal();report={"terminal_PLACE_witnesses":[],"queries":[]}
 size=[1200,900];captures=[];visibility={};readbacks={}
 with GeneralCycleSession(validate(candidate)[1],CycleBudget(),report) as scene:
  state=scene.initial_state();scene.apply(copy.deepcopy(state))
  roots=check_bases(scene)
  frames=world_frames(scene.scene,scene.tasks)
  objects={**scene.loaded["object_ids"],**{name:arm["body"] for name,arm in scene.robots.items()}}
  def capture(camera):
   view=p.computeViewMatrix(camera["eye"],camera["target"],camera["up"])
   projection=p.computeProjectionMatrixFOV(48.,size[0]/size[1],.05,10.)
   w,h,rgba,depth,mask=p.getCameraImage(*size,viewMatrix=view,projectionMatrix=projection,
       renderer=p.ER_TINY_RENDERER,flags=p.ER_SEGMENTATION_MASK_OBJECT_AND_LINKINDEX,
       lightDirection=[-1.,-1.,3.],shadow=0,lightAmbientCoeff=.65,lightDiffuseCoeff=.35,lightSpecularCoeff=0.)
   return np.asarray(rgba,dtype=np.uint8).reshape(h,w,4)[:,:,:3].copy(),np.asarray(mask).reshape(h,w)
  for i,camera in enumerate(CAMERAS):
   rgb,seg=capture(camera);again,_=capture(camera)
   if not np.array_equal(rgb,again):raise ValueError("nonreproducible render pixels")
   captures.append(Image.fromarray(rgb));visibility[str(i)]={name:int(np.count_nonzero((seg>=0)&((seg&((1<<24)-1))==body))) for name,body in objects.items()}
  for name,body in objects.items():
   pos,quat=p.getBasePositionAndOrientation(body);readbacks[name]={"position_m":list(pos),"quaternion_xyzw":list(quat)}
  required={"UR5e","Fanuc","assembly_fixture",*("P"+str(i) for i in range(8))}
  if any(sum(v.get(name,0) for v in visibility.values())==0 for name in required):raise ValueError("required scene object invisible:"+str(visibility))
  physical=copy.deepcopy(scene.scene["physical_objects"])
 image=Image.new("RGB",(size[0]*2,size[1]),(255,255,255))
 for i,capture_image in enumerate(captures):image.paste(capture_image,(i*size[0],0))
 stream=io.BytesIO();image.save(stream,format="PNG",compress_level=9,optimize=False);png=stream.getvalue()
 manifest={"schema":"case2_initial_scene_visual_manifest_v1","render_version":VERSION,
  "renderer":"pybullet.ER_TINY_RENDERER","cameras":CAMERAS,"panel_size_px":size,"image_size_px":list(image.size),
  "image_sha256":hashlib.sha256(png).hexdigest(),"pixels_sha256":hashlib.sha256(image.tobytes()).hexdigest(),
  "mime_type":"image/png","annotation_mode":"none","physical_markers_added":False,
  "sources":"Logical source frames with actual P1-P7 and P6 support bodies; no station markers invented",
  "reference":"Actual nominal evaluator initial state; P0 installed, P1-P7 at source; both robots HOME, tools open/vacuum off; no optimization claim",
  "candidate":candidate,"candidate_sha256":fingerprint(candidate),"initial_state":state,
  "base_checks":roots,"task_frames":frames,"physical_objects":physical,"body_readbacks":readbacks,
  "visible_pixels":visibility,"repeat_capture_identical":True,
  "renderer_source_sha256":hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
  "environment":{"python":platform.python_version(),"pybullet":importlib.metadata.version("pybullet"),"numpy":np.__version__,"pillow":importlib.metadata.version("Pillow")}}
 manifest["manifest_sha256"]=fingerprint(manifest)
 return png,manifest
