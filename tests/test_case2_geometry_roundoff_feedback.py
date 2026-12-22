"""Pure geometric and fake-loop qualification; no real API or scene."""
import copy,json,math,sys
from decimal import Decimal as D
from pathlib import Path
import pytest
ROOT=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(ROOT/"src"),str(ROOT/"scripts/case2")]
from thesis.benchmarks.case2_geometry_predicates import rectangles_overlap
from thesis.benchmarks.industrial_kitting_domain import rectangle_corners,rectangles_overlap as case1_overlap
from thesis.benchmarks.case2_domain import load_case2_domain_definition,_world_corners
from thesis.benchmarks.case2_candidate import PlanarPose
from thesis.experiments import case2_vlm_prompt_v4 as model
import vlm_loop_prompt_v4 as runner
from stop_feedback_v2 import first_stop
from test_case2_vlm_three_proposals import Fake

@pytest.fixture(autouse=True)
def offline(monkeypatch):
 import pybullet
 from google import genai
 monkeypatch.setattr(pybullet,"connect",lambda *a,**k:pytest.fail("no physics"))
 monkeypatch.setattr(genai,"Client",lambda *a,**k:pytest.fail("no API"))


def historical():
 return json.loads((ROOT/"results/case2/vlm/v3_smoke_2x2_seed7_20261019/results.json").read_bytes())


def test_exact_decimal_source_construction_is_contact_and_historical_result_immutable():
 # Verify the exact millimetre STL bounds, not a decimalized rounded report.
 from thesis.benchmarks.case2_static_scene import build_case2_static_scene,_mesh_vertices
 scene=build_case2_static_scene("v1")
 objects={o["name"]:o for o in scene["physical_objects"]}
 for name,extent in (("P5",40.),("P7",140.)):
  vertices=_mesh_vertices((ROOT/objects[name]["geometry"]["collision_mesh"]).read_bytes())
  assert float(vertices[:,0].min())==-extent and float(vertices[:,0].max())==extent
 # STL-local bounds and the existing +20 mm source envelope, in exact decimal.
 p5=(D("0.04")-D("-0.04")+D("0.02"))
 p7=(D("0.14")-D("-0.14")+D("0.02"))
 assert p5==D("0.1") and p7==D("0.3")
 assert D("0.4")+p5/2==D("0.6")-p7/2==D("0.45")
 saved=historical();row=saved["payload"]["rows"][3]
 assert row["category"]=="out_of_domain" and saved["best"] is None
 definition=load_case2_domain_definition();boxes=dict(definition.footprints)
 a=_world_corners(PlanarPose(**row["selector"]["layout"]["source_P5"]),boxes["source_P5"][0])
 b=_world_corners(PlanarPose(**row["selector"]["layout"]["source_P7"]),boxes["source_P7"][0])
 assert case1_overlap(a,b) and not rectangles_overlap(a,b)
 assert max(x for x,y in a)-min(x for x,y in b)==5.551115123125783e-17
 candidate=model.selector.decode(row["selector"])
 assert model.selector.model.preflight(candidate)["in_domain"] is True
 rejected=model.selector.model.preflight(model.selector.decode(saved["payload"]["rows"][2]["selector"]))
 assert rejected["in_domain"] is False
 assert any(set(r.get("resources",[]))=={"source_P7","assembly_fixture"} for r in rejected["failure_details"])


@pytest.mark.parametrize("yaw",[0.,.17,-.65,math.pi/2,math.pi])
@pytest.mark.parametrize("gap,expected",[(.01,False),(1e-10,False),(0.,False),(-1e-13,True),(-1e-10,True),(-.025,True)])
def test_oriented_separation_contact_and_real_small_overlap(yaw,gap,expected):
 a=rectangle_corners(.2,-.1,yaw,.1,.095)
 # Touching on the local X axis; rotating the entire scene preserves relation.
 distance=.2+gap
 b=rectangle_corners(.2+distance*math.cos(yaw),-.1+distance*math.sin(yaw),yaw,.3,.22)
 assert rectangles_overlap(a,b) is expected
 assert rectangles_overlap(b,a) is expected


@pytest.mark.parametrize("scale",[.01,1.,100.])
def test_roundoff_rule_scales_without_fixed_metric_allowance(scale):
 a=rectangle_corners(.4*scale,-.3*scale,0,.1*scale,.095*scale)
 b=rectangle_corners(.6*scale,-.3*scale,0,.30000000000000004*scale,.22*scale)
 assert not rectangles_overlap(a,b)
 c=rectangle_corners((.6-1e-10)*scale,-.3*scale,0,.3*scale,.22*scale)
 assert rectangles_overlap(a,c)


def test_first_stop_from_actual_compacts_and_corruption_is_not_ignored(tmp_path):
 from compact_export_v2 import store
 root=ROOT/"results/case2/vlm/v3_smoke_2x2_seed7_20261019"
 for i,task,reason in [(0,"P3","portfolio_wall_guard"),(1,"P1","phase_max_ik_trials:place")]:
  p=next((root/f"e/proposal_{i:03d}/evaluation").glob("0000_*/compact_000.json"))
  stop=first_stop(p)
  assert stop["task"]==task and stop["action"]==task and stop["reason"]==reason
  assert stop["phase"]==("pre_place" if i==0 else "place")
  assert stop["last_attempted_phase"]==stop["phase"]
  assert stop["search_method"]==("RRT" if i==0 else "direct")
 # An invalid compact envelope cannot silently degrade to an empty stop.
 p=tmp_path/"corrupt.json";p.write_text(json.dumps({"payload":{"metadata":{}},"sha256":"bad"}))
 with pytest.raises(ValueError,match="integrity"):first_stop(p)


def test_fake_best_null_feedback_precise_stops_and_resume(tmp_path):
 root=tmp_path/"smoke";image=ROOT/"results/case2/vlm/context_initial_scene_v1_20261019"
 runner.prepare(root,image/"scene.png",image/"manifest.json")
 nominal={"layout":copy.deepcopy(model.selector.model.nominal()["layout"]),"order_id":model.baseline(json.loads((image/"manifest.json").read_bytes()))["reference_order_id"]}
 fake=Fake([{"candidates":[nominal,nominal]},{"candidates":[nominal,nominal]}]);count=[]
 def evaluate(candidate,*args):
  i=len(count);count.append(i)
  task,phase,reason,status=("P3","pre_place","portfolio_wall_guard","timeout") if i%2==0 else ("P1","place","phase_max_ik_trials:place","path_search_exhausted")
  report={"candidate":candidate,"evaluation_status":status,"simulation_complete":False,"validation_complete":False,"failure_reasons":[reason],
   "actions":[{"id":task,"kind":"task","status":status}],"branch_portfolios":[{"task":task,"search":{"task":task,"status":status,"reason":reason,"visits":[{"phase":"RRT","stage":phase,"reason":reason}]}}]}
  return report,dict.fromkeys(runner.engine.v2.store.RUNTIME_FIELDS,0)
 rows=runner.run(root,client=fake,evaluate=evaluate)
 assert len(rows)==len(count)==4 and runner.engine.read(root/"results.json")["best"] is None
 ref=json.loads(fake.calls[1]["contents"][0].split(model.MARKER)[1])["previous_generation"]
 assert ref["category_counts"]=={"search_inconclusive":2} and ref["parents"]==[] and ref["no_complete_parent"]
 for row,task,reason in zip(ref["outcomes"],["P3","P1"],["portfolio_wall_guard","phase_max_ik_trials:place"]):
  w=row["first_witness"]
  assert w["task"]==w["action"]==task and w["reason"]==reason
  assert w["phase"]==("pre_place" if task=="P3" else "place") and w["search_method"]=="RRT"
 assert "feasibility remains undetermined" in ref["interpretation"]["search_inconclusive"]
 runner.run(root,resume=True,client=Fake([]),evaluate=lambda *a:pytest.fail("duplicate evaluation"))
 assert runner.engine.read(root/"results.json")["consumed"]==4
