"""Native existing STEP primitive qualification in the separate CAD environment."""
import importlib.metadata
import json
import os
assert os.environ.get("LAYOUTGINEER_NATIVE_GUARD_ACTIVE")=="1", "Native guard startup must succeed"
from pathlib import Path
import sys
import numpy as np
import cadquery as cq
import OCP
from thesis.simulation.case2.cad_worker import cad_inputs,CAD
from thesis.simulation.case2.cad_primitives import move_step,audit_pair
records,hashes=cad_inputs()
shape=cq.importers.importStep(str(CAD/records['P1']['files']['step'])).solids().vals()
assert len(shape)==1 and shape[0].isValid()
shape=shape[0];volume=shape.Volume()
self_result=audit_pair(shape,shape)
box=shape.BoundingBox();matrix=np.eye(4);matrix[0,3]=box.xmax-box.xmin+100.
moved=move_step(shape,matrix)
clear_result=audit_pair(shape,moved)
result={'python':sys.version.split()[0],'cadquery':cq.__version__,'OCP':getattr(OCP,'__version__',None),'numpy':np.__version__,'part':'P1','source_sha256':hashes,'source_volume_mm3':volume,'manifest_volume_mm3':records['P1']['volume_mm3'],'volume_difference_mm3':volume-records['P1']['volume_mm3'],'self_common':self_result,'separated_common':clear_result,'separation_transform_mm':matrix.tolist(),'units':'Original STEP mm, unchanged move_step rigid transform; no fuzzy override'}
with (Path(os.environ['LAYOUTGINEER_NATIVE_OUTPUT'])/'cad_primitives.json').open('x') as out:json.dump(result,out,indent=2,allow_nan=False)
assert self_result['reliable'] and self_result['intersection_volume_mm3']>0
assert clear_result['reliable'] and clear_result['intersection_volume_mm3']==0
print('Native STEP import and both-order positive/zero primitive checks passed')
