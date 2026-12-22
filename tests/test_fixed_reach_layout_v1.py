"""Offline-only qualification of fixed-reference reach-aware construction."""
import copy,json,math,sys,random
from pathlib import Path
import pytest
ROOT=Path(__file__).resolve().parents[1];sys.path[:0]=[str(ROOT/"src"),str(ROOT/"scripts/case2")]
from thesis.experiments import fixed_reach_layout_v1 as p
from thesis.experiments import free_footprint_transport_v1 as g
from thesis.experiments import reach_region_transport_v1 as c

@pytest.fixture(autouse=True)
def offline(monkeypatch):
    import pybullet
    from google import genai
    def forbidden(*a,**kw):pytest.fail("real API/IK/physics forbidden")
    monkeypatch.setattr(genai,"Client",forbidden)
    for n in ("connect","loadURDF","calculateInverseKinematics","stepSimulation"):monkeypatch.setattr(pybullet,n,forbidden)

def square(a,b,c_,d):return [(a,c_),(b,c_),(b,d),(a,d)]
def raw(i=0):return p.propose("random",7,i)["raw"]

def test_curved_disk_area_and_hole_not_polygonal_approximation():
    r=c.intersect(g.decompose(square(-2,2,-2,2),[]),(0.,0.,1.),(0.,0.,.3))
    assert r["area"]==pytest.approx(math.pi*(1-.09),abs=1e-11)
    for u in (.001,.1,.5,.9,.999):
        point,selection=c.choose(r,u,.4);assert .3<=math.hypot(*point)<=1
    assert r["trace"]["estimated_area_error_m2"]<1e-9

def test_disconnected_components_all_available():
    r=c.intersect(g.decompose(square(-2,2,-2,2),[square(-.1,.1,-3,3)]),(0.,0.,1.))
    assert len(r["trace"]["components"])==2
    a,_=c.choose(r,.1,.5);b,_=c.choose(r,.9,.5)
    assert a[0]<-.1 and b[0]>.1

def test_empty_no_snap_resampling_or_yaw_change():
    r=c.intersect(g.decompose(square(3,4,3,4),[]),(0.,0.,1.))
    assert not r["area"]
    with pytest.raises(c.Unresolved):c.choose(r,.5,.5)

def test_fixed_reference_and_deterministic_four_methods():
    rows=[p.decode(raw(),m,"same") for m in p.METHODS]
    scientific=lambda r:{k:v for k,v in r.items() if k!="wall_s"}
    assert all(scientific(r)==scientific(rows[0]) for r in rows)
    assert rows[0]["admitted"]
    assert rows[0]["raw"]==raw()
    for n in p.FIXED:assert rows[0]["layout"][n]==p.reference()["poses"][n]
    assert [e["resource"] for e in rows[0]["trace"]]==list(p.SOURCES)

def test_original_gate_checks_all_seven_and_integrity():
    r=p.decode(raw());cert=r["preflight"]
    assert len(cert["checks"])==7 and all(x["decision"]=="not_excluded" for x in cert["checks"])
    assert p.old.reach.verify_certificate(cert,r["candidate"])
    bad=copy.deepcopy(cert);bad["checks"][0]["margin_mm"]+=1
    with pytest.raises(ValueError):p.old.reach.verify_certificate(bad,r["candidate"])

def test_disk_reduction_matches_matrix_for_yaws_and_boundaries():
    rng=random.Random(19)
    for task in p.old.reach.TASKS:
        candidate=p.old.pilot.nominal()
        for _ in range(10):
            yaw=rng.uniform(-math.pi,math.pi);outer,inner,_=p.reach_disks(task,yaw,candidate["layout"])
            for radius in (outer[2]-1e-7,outer[2]+1e-7, inner[2]-1e-7 if inner else 0.):
                phi=rng.uniform(-math.pi,math.pi)
                candidate["layout"]["source_"+task]=dict(x=outer[0]+radius*math.cos(phi),y=outer[1]+radius*math.sin(phi),yaw=yaw)
                cert=p.old.reach.check_task(candidate,task)
                included=radius<=outer[2] and (inner is None or radius>=inner[2])
                assert included==(cert["decision"]=="not_excluded")

def test_parser_21_dimensions_22_orders_all_values():
    q=raw()
    for o in p.old.inputs()[1]["records"]:
        q["order_id"]=o["order_id"];assert p.parse(json.dumps(q))==q
    for value in (0.,math.nextafter(1.,0.),.12345678912345678):
        q["genes"]=[value]*21;assert p.parse(q)==q
    for value in (True,1.,-1e-10,float("nan")):
        q["genes"]=[value]*21
        with pytest.raises((ValueError,TypeError)):p.parse(q)

def test_numeric_cap_preserves_raw_partial_and_failure():
    q=raw();r=p.decode(q,caps=dict(edge_pairs=0,slabs=2000,cells=20000))
    assert r["category"]=="construction_numeric_unresolved" and r["raw"]==q and r["candidate"] is None
    assert r["failure"]["reason"]=="edge_pair_cap" and r["trace"]

def test_fake_batches_invalid_missing_duplicates_and_parity(monkeypatch):
    original=p.decode;calls=[]
    def fake(raw,method="random",raw_id=None,caps=None):
        calls.append((method,raw_id))
        try:p.parse(raw)
        except ValueError:return dict(category="input_invalid",candidate=None,admitted=False)
        return dict(category="constructed",candidate_sha256=p.fingerprint(raw),admitted=True,raw=raw)
    monkeypatch.setattr(p,"decode",fake)
    q=raw();text=json.dumps(dict(candidates=[q,q,dict(q,genes=[1.]*21)]))
    a=p.consume_batch(text,"base");b=p.consume_batch(text,"rcp")
    assert a["consumed"]==b["consumed"]==6
    assert a["slots"][1]["duplicate_of"]==0 and a["slots"][2]["category"]=="input_invalid"
    assert all(r["category"]=="missing_response" for r in a["slots"][3:])
    assert a["slots"]==b["slots"]
    assert p.consume_batch("{}", "base")["consumed"]==6

def incomplete(i,n,tasks,phase,category):
    return dict(raw_id=i,method="ga",raw=raw(i),result=dict(category=category,
        preflight=dict(checks=[dict(decision="not_excluded")]*n+[dict(decision="certified_unreachable")]*(7-n)),
        completed_action_ids=["P"+str(j) for j in range(1,tasks+1)],
        first_stop=dict(task="P"+str(tasks+1),waypoint=phase,reason="recorded"),
        M=999,J=999,complete_cycle_PASS=False))

def test_diagnostic_order_is_lexicographic_never_J():
    a=incomplete(0,7,1,"pre_place","search_inconclusive");b=incomplete(1,6,5,"place","measured_collision")
    d=incomplete(2,7,2,"pre_grasp","geometry_unresolved")
    assert [r["raw_id"] for r in p.ordered([a,b,d])]==[2,0,1]
    f=p.feedback("ga",[a,b,d]);assert f["best"] is None
    assert all(r["M"] is None and r["J"] is None for r in f["outcomes"])
    assert {r["category"] for r in f["outcomes"]}=={"search_inconclusive","measured_collision","geometry_unresolved"}

def test_GA_no_J_selection_and_crossover_explicitly_versioned():
    parents=[incomplete(i,7,i%3,"pre_grasp","search_inconclusive") for i in range(10)]
    a=p.propose("ga",7,0,1,parents);b=p.propose("ga",7,0,1,parents)
    assert a==b and a["operator_trace"]["version"]==p.SELECTION_VERSION
    assert a["operator_trace"]["selection"] and a["operator_trace"]["crossover"] and a["operator_trace"]["mutation"]
    assert "without J" in a["operator_trace"]["mode"]
    assert p.parse(a["raw"])==a["raw"] and a["repairs"]==a["resamples"]==0

def test_prompt_Base_RCP_only_fixed_block_no_source_nominal_examples():
    base=p.prompt("base");rcp=p.prompt("rcp")
    assert p.strip_rcp(rcp)==base
    assert "21 finite genes" in base and "Start without" in base
    refinement=p.prompt("base",1,dict(best=None,outcomes=[]))
    assert "Start without" not in refinement and '"best":null' in refinement
    for n,pose in p.old.pilot.nominal()["layout"].items():
        if n.startswith("source_"):
            assert json.dumps(pose,sort_keys=True,separators=(",",":")) not in base
    with pytest.raises(ValueError):p.feedback("base",[dict(method="rcp")])


def test_curved_numeric_cap_keeps_partial_cells_and_does_not_retry(monkeypatch):
    q=raw()
    monkeypatch.setitem(c.CAPS,"pieces",0)
    r=p.decode(q)
    assert r["category"]=="construction_numeric_unresolved" and r["raw"]==q
    assert r["failure"]["reason"]=="curved_cell_cap"
    partial=r["trace"][-1]["free_region"]
    assert partial["pieces"] and not partial["calculation_complete"]
    assert r["resamples"]==r["repairs"]==r["backtracking"]==0
