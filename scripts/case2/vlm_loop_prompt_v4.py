"""Versioned prompt-v4 facade over the unchanged Case2 loop engine.

Preparation and verification are offline. run/resume need explicit CLI opt-in.
Historical manifests/results are immutable. New runs bind the current numeric
predicate and stop-feedback helper through the existing source-hash guards.
"""
import argparse,json,sys
from pathlib import Path
from contextlib import contextmanager
from unittest.mock import patch
ROOT=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(ROOT/"src"),str(ROOT/"scripts/case2")]
import vlm_loop_v1 as engine
from thesis.experiments import case2_vlm_prompt_v4 as model
from journal_windows_v2 import atomic_json
_ORIGINAL_HASHES=engine.code_hashes
_ORIGINAL_VERIFIED=engine.verified

def code_hashes():
 values=_ORIGINAL_HASHES()
 for p in (Path(__file__),Path(model.__file__),Path(model.legacy.__file__),Path(model.legacy.legacy.__file__)):
  values[p.relative_to(ROOT).as_posix()]=engine.sha(p)
 return values

def refinement_template(image_manifest,count):
 return model.prompt(image_manifest,count,1,{"$feedback":"generated solely from generation_000 outcomes using the frozen feedback function"})

def descriptor(config):
 return {"batch_size":config["batch_size"],"generations":config["generations"],"proposal_slots":config["batch_size"]*config["generations"],
  "generation_seeds":[config["generation_seed"]+i for i in range(config["generations"])],"planning_seed":7,
  "top_k":config["top_k"],"order":"all generation_000 proposals, then generation_001 with immediately previous generation feedback; serial evaluation",
  "no_replacement":True,"minimum_distance_from_nominal":None}

def _verified(root):
 root=Path(root).resolve();m=_ORIGINAL_VERIFIED(root)
 if m.get("prompt_version")!=model.PROMPT_VERSION:raise ValueError("v4_prompt_version")
 for key,name in (("prompt_policy_sha256","prompt_policy.json"),("initial_prompt_sha256","initial_prompt.txt"),("refinement_template_sha256","refinement_template.txt")):
  if engine.sha(root/name)!=m[key]:raise ValueError("v4_prompt_artifact_integrity:"+name)
 if engine.read(root/"prompt_policy.json")!=model.policy():raise ValueError("v4_prompt_policy_changed")
 image=engine.read(root/"context/manifest.json");count=m["config"]["batch_size"]
 if (root/"initial_prompt.txt").read_bytes()!=model.prompt(image,count,0,None).encode("utf-8"):raise ValueError("v4_initial_prompt_changed")
 if (root/"refinement_template.txt").read_bytes()!=refinement_template(image,count).encode("utf-8"):raise ValueError("v4_refinement_template_changed")
 if m["baseline_reference"]!=model.baseline(image) or m["protocol"]!=descriptor(m["config"]):raise ValueError("v4_baseline_protocol_changed")
 return m

@contextmanager
def binding():
 with patch.object(engine,"model",model),patch.object(engine,"code_hashes",code_hashes),patch.object(engine,"verified",_verified):yield

def prepare(root,image,image_manifest,*,batch_size=2,generations=2,seed=7,top_k=2):
 root=Path(root).resolve()
 with binding():
  manifest=engine.prepare(root,image,image_manifest,batch_size=batch_size,generations=generations,seed=seed,top_k=top_k)
  m=engine.read(root/"context/manifest.json")
  atomic_json(root/"prompt_policy.json",model.policy())
  (root/"initial_prompt.txt").write_bytes(model.prompt(m,batch_size,0,None).encode("utf-8"))
  (root/"refinement_template.txt").write_bytes(refinement_template(m,batch_size).encode("utf-8"))
  manifest.update(prompt_version=model.PROMPT_VERSION,prompt_policy_sha256=engine.sha(root/"prompt_policy.json"),
   initial_prompt_sha256=engine.sha(root/"initial_prompt.txt"),refinement_template_sha256=engine.sha(root/"refinement_template.txt"),
   baseline_reference=model.baseline(m),protocol=descriptor(manifest["config"]))
  atomic_json(root/"manifest.json",manifest);(root/"manifest.sha256").write_text(engine.sha(root/"manifest.json")+"\n",encoding="ascii")
  return _verified(root)

def verified(root):
 with binding():return _verified(root)

def run(root,**kwargs):
 with binding():return engine.run(root,**kwargs)

if __name__=="__main__":
 p=argparse.ArgumentParser(description=__doc__);p.add_argument("mode",choices=("prepare","verify","run","resume"));p.add_argument("--root",type=Path,required=True)
 p.add_argument("--image",type=Path);p.add_argument("--image-manifest",type=Path);p.add_argument("--batch-size",type=int,default=2);p.add_argument("--generations",type=int,default=2);p.add_argument("--seed",type=int,default=7);p.add_argument("--top-k",type=int,default=2);p.add_argument("--execute-loop",action="store_true");a=p.parse_args()
 if a.mode=="prepare":print(json.dumps(prepare(a.root,a.image,a.image_manifest,batch_size=a.batch_size,generations=a.generations,seed=a.seed,top_k=a.top_k),indent=2))
 elif a.mode=="verify":
  m=verified(a.root);print(json.dumps({"integrity":"PASS","version":m["prompt_version"],"protocol":m["protocol"]},indent=2))
 else:
  if not a.execute_loop:p.error("explicit --execute-loop required")
  print(json.dumps(run(a.root,resume=a.mode=="resume"),indent=2))
