"""Opt-in 21-source-gene protocol. Fixed verified bases/fixture, original gates."""
import copy,math,time,json,random,hashlib
from functools import lru_cache
import numpy as np
from thesis.experiments import constructive_layout_v1 as old
from thesis.experiments import reach_region_transport_v1 as curved
from thesis.benchmarks.case2_cycle_candidate import fingerprint
from thesis.benchmarks.case2_candidate import PlanarPose
from thesis.benchmarks.case2_domain import _world_corners
from thesis.benchmarks.case2_capability_frames_v1 import local_frames,planar_frame,sha
from thesis.kinematics.ur5e_analytic_ik import tcp_to_ee_link_transform
VERSION="fixed_reference_source_reach_constructive_v1"
SELECTION_VERSION="incomplete_necessary_progress_tournament_v1"
SOURCES=tuple("source_P"+str(i) for i in range(1,8))
FIXED=("UR5e_base","Fanuc_base","assembly_fixture")
METHODS=old.METHODS
PHASES=("pre_grasp","grasp","retreat_pick","pre_place","place","retreat_place")
START="\nRCP_FIXED_REACH_BEGIN\n";END="\nRCP_FIXED_REACH_END\n"

@lru_cache(maxsize=1)
def reference():
    candidate=old.pilot.nominal()
    root=old.pilot.ROOT
    verified=root/"results/case2/pc5/evaluation/candidates/0000.json"
    qualification=root/"results/case2/pc5/qualification.json"
    envelope=json.loads(qualification.read_bytes());q=envelope["payload"]
    manifest=root/"results/case2/pc5/manifest.json";mp=json.loads(manifest.read_bytes())
    report=root/"results/case2/pc5/report.json"
    if fingerprint(q)!=envelope["sha256"] or fingerprint(mp["payload"])!=mp["sha256"]:
        raise ValueError("verified_reference_seal")
    if q["control_manifest_sha256"]!=sha(manifest) or q["report_sha256"]!=sha(report):
        raise ValueError("verified_reference_artifact")
    check=json.loads(verified.read_bytes())
    if fingerprint(check)!=mp["payload"]["candidate_sha256"]:raise ValueError("verified_candidate_binding")
    if q["status"]!="PASS" or any(candidate["layout"][n]!=check["layout"][n] for n in FIXED):
        raise ValueError("verified_fixed_reference_identity")
    return dict(verification=dict(candidate_path=str(verified),candidate_file_sha256=sha(verified),
        qualification_path=str(qualification),qualification_sha256=sha(qualification),
        manifest_sha256=sha(manifest),report_sha256=sha(report)),poses={n:copy.deepcopy(candidate["layout"][n]) for n in FIXED},
        source=str(old.pilot.NOMINAL),sha256=sha(old.pilot.NOMINAL),
        provenance="Pinned verified nominal reference, fixed three resources only; no source pose supplied as seed.")

def contract():
    return dict(version=VERSION,dimensions=21,genes_resource_order=list(SOURCES),placement_order=list(FIXED+SOURCES),
        fixed_reference=reference(),orders=22,catalog_sha256=old.world.CATALOG_SHA256,
        table_bounds=old.inputs()[0].table_bounds,decoder=curved.VERSION,polygon_geometry=old.geo.VERSION,
        quantiles="Triplet [u,v,a]; yaw=assigned_base_yaw+2*pi*a-pi. u is area quantile over all curved cells, v vertical quantile in selected cell. No grid.",
        reach_region="Table containment minus oriented Minkowski obstacles intersected with yaw-specific Fanuc disk or UR5e annulus.",
        arithmetic="Reach disks use upper envelope of original arithmetic guards for transform scale <=10 m. Original preflight v3 rechecks every decoded candidate; any discrepancy consumes the slot, never repaired.",
        guard_scale_cap_m=10.,curved_caps=curved.CAPS,polygon_caps=old.geo.CAPS,
        boundary_policy="No positive area is a construction failure, not proof of global physical impossibility; measure-zero boundaries retained in geometry but not sampled.",
        preflight=old.reach.VERSION,methods=list(METHODS),repair=False,resampling=False,backtracking=False,
        selection_version=SELECTION_VERSION,objective="M/J only for full cycle and continuous replay PASS")

def parse(raw):
    raw=old.world.json_value(raw);old.world.v1.exact(raw,("version","genes","order_id"),"fixed_source_selector")
    if raw["version"]!=VERSION:raise ValueError("version")
    if type(raw["genes"]) is not list or len(raw["genes"])!=21 or any(type(v) not in (int,float) or not math.isfinite(v) or not 0<=v<1 for v in raw["genes"]):
        raise ValueError("21_finite_genes_[0,1)")
    if raw["order_id"] not in {r["order_id"] for r in old.inputs()[1]["records"]}:raise ValueError("order_id")
    return copy.deepcopy(raw)

def reach_disks(task,yaw,layout):
    """Affine XY translation has unit rotational Jacobian in robot frame."""
    d=local_frames();row=next(t for t in d["tasks"] if t["task"]==task)
    robot="Fanuc" if task in old.reach.FANUC_TASKS else "UR5e"
    b=layout[robot+"_base"];z=d["frame_Z_m"]
    base=planar_frame(b,z["robot_base"])
    T=np.linalg.inv(base)@planar_frame(dict(x=0.,y=0.,yaw=yaw),z["sources"]["source_"+task])@np.array(row["waypoints"]["pre_grasp"]["T_parent_TCP"])
    eps=np.finfo(float).eps
    if robot=="Fanuc":
        m,_=old.reach.description();tail=T@np.linalg.inv(np.array(m["T_L6_TCP"]))
        offset=tail[:3,3]-np.array(m["anchor_base_m"])
        cert=old.reach.fan.certificate(T,m)
        R=m["radius_m"]+cert["existing_FK_acceptance_allowance_m"]+256*eps*10
        radius2=R*R-offset[2]**2;inner=0.
        provenance=dict(robot=robot,offset_base_m=offset.tolist(),radius3_m=R,guard_m=256*eps*10)
    else:
        from thesis.benchmarks import ur5e_preflight_v2 as ur
        m=ur.legacy;ee=tcp_to_ee_link_transform(T)
        offset=ee[:3,3]-m.D6*ee[:3,0];offset[2]-=m.D1
        g=128*eps*10;g2=128*eps*100
        span=abs(m.A2)+abs(m.A3)+m.D5+2*g
        radius2=m.D4**2+g2+span**2-max(0.,abs(offset[2])-g)**2
        inner=math.sqrt(max(0.,m.D4**2-g2))
        provenance=dict(robot=robot,offset_base_m=offset.tolist(),guard_m=g,guard_m2=g2,
            derivation="rho2>=D4^2-g2; rho2<=D4^2+g2+(abs(A2)+abs(A3)+D5+2*g)^2-max(0,abs(z)-g)^2")
    c,s=math.cos(b["yaw"]),math.sin(b["yaw"])
    center=(-c*offset[0]+s*offset[1],-s*offset[0]-c*offset[1])
    # offset includes inverse(base) translation: center already in world XY.
    outer=(*center,math.sqrt(max(0.,radius2)))
    return outer,(*center,inner) if inner else None,provenance

def decode(raw,method="random",raw_id=None,caps=None):
    if method not in METHODS:raise ValueError("method")
    tick=time.perf_counter();trace=[];layout=copy.deepcopy(reference()["poses"])
    try:raw_hash=fingerprint(raw);saved=copy.deepcopy(raw)
    except (ValueError,TypeError):saved=dict(non_JSON_input_repr=repr(raw));raw_hash=hashlib.sha256(repr(raw).encode()).hexdigest()
    result=dict(version=VERSION,raw_id=raw_id,raw=saved,raw_sha256=raw_hash,layout=layout,trace=trace,
        category="input_invalid",failure=None,candidate=None,candidate_sha256=None,domain=None,preflight=None,admitted=False,
        repairs=0,resamples=0,backtracking=0)
    try:sel=parse(raw)
    except (ValueError,TypeError) as exc:
        result.update(failure=str(exc),wall_s=time.perf_counter()-tick);return result
    definition,_=old.inputs();footprints=dict(definition.footprints);name=None
    try:
        for i,name in enumerate(SOURCES):
            task=name[7:];F=old.frame(name,layout);u,v,a=sel["genes"][3*i:3*i+3]
            yaw=old.previous.prior.wrap(F[2]+2*math.pi*a-math.pi)
            entry=dict(resource=name,genes=[u,v,a],frame=list(F),yaw_world=yaw,obstacles=[]);trace.append(entry)
            x0,x1,y0,y1=old.contained.translation_intervals(name,yaw,definition)
            if x1<=x0 or y1<=y0:
                result.update(category="free_space_empty",failure=name+":no_positive_containment");break
            container=[(x0,y0),(x1,y0),(x1,y1),(x0,y1)]
            mobile=[_world_corners(PlanarPose(0.,0.,yaw),b) for b in footprints[name]]
            obstacles=[]
            for fixed,pose in layout.items():
                for box in footprints[fixed]:
                    corners=_world_corners(PlanarPose(**pose),box)
                    for moving in mobile:
                        poly=old.geo.hull([(old.geo.Q(x)-old.geo.Q(mx),old.geo.Q(y)-old.geo.Q(my)) for x,y in corners for mx,my in moving])
                        obstacles.append(poly);entry["obstacles"].append(dict(pair=[name,fixed],polygon=old.geo.serial(poly)))
            polygon=old.geo.decompose(container,obstacles,caps);entry["polygon_region"]=polygon["trace"]
            outer,inner,proof=reach_disks(task,yaw,layout)
            entry["reach_reduction"]=proof;entry["free_region"]={};region=curved.intersect(polygon,outer,inner,entry["free_region"])
            if not region["area"]:
                result.update(category="free_space_empty",failure=name+":table_free_reach_intersection_no_positive_area");break
            (x,y),selection=curved.choose(region,u,v);entry["selection"]=selection
            pose=dict(x=float(x),y=float(y),yaw=float(yaw));layout[name]=pose;entry["pose_world"]=copy.deepcopy(pose)
        else:
            candidate=old.world.decode(dict(layout=layout,order_id=sel["order_id"]))
            domain=old.pilot.preflight(candidate,definition)
            certificate=old.reach.check(candidate) if domain["in_domain"] else None
            result.update(candidate=candidate,candidate_sha256=fingerprint(candidate),domain=domain,preflight=certificate,
                admitted=bool(certificate and certificate["decision"]=="not_excluded"),
                category="constructed" if domain["in_domain"] else "construction_domain_mismatch",
                failure=None if domain["in_domain"] else domain["failure_details"])
    except (old.geo.NumericalUnresolved,ArithmeticError) as exc:
        result.update(category="construction_numeric_unresolved",failure=dict(resource=name,type=type(exc).__name__,reason=str(exc)))
    result.update(geometry_sha256=fingerprint(trace),wall_s=time.perf_counter()-tick)
    return result

def consume_batch(text,method,expected=6):
    if method not in METHODS:raise ValueError("method")
    try:
        value=old.world.json_value(text);old.world.v1.exact(value,("candidates",),"batch")
        if type(value["candidates"]) is not list:raise ValueError("candidates_array")
        entries=value["candidates"];error=None if len(entries)==expected else "batch_count_mismatch"
    except (ValueError,TypeError) as exc:entries=[];error=str(exc)
    rows=[];seen={}
    for i in range(max(expected,len(entries))):
        if i>=len(entries):row=dict(raw_id=i,category="missing_response",raw=None,candidate=None,admitted=False)
        else:row=decode(entries[i],method,i)
        key=row.get("candidate_sha256");row["duplicate_of"]=seen.get(key) if key else None
        if key:seen.setdefault(key,i)
        row["proposal_consumed"]=True;rows.append(row)
    return dict(expected_slots=expected,raw_entries=len(entries),consumed=len(rows),error=error,slots=rows,
        response_sha256=hashlib.sha256(text.encode()).hexdigest())

def evidence_rank(row):
    """No imputed success: unknown evidence ranks below known zero."""
    result=row.get("result",row);cert=result.get("preflight") or result.get("reachability_certificate")
    n=sum(c["decision"]=="not_excluded" for c in cert.get("checks",[])) if cert else -1
    completed=result.get("completed_action_ids")
    count=sum(x in ("P1","P2","P3","P4","P5","P6","P7") for x in completed) if completed is not None else -1
    stop=result.get("first_stop") or result.get("diagnostic_first_stop") or {}
    phase=stop.get("waypoint") or stop.get("phase")
    progress=PHASES.index(phase) if phase in PHASES else -1
    return (n,count,progress)

def complete(row):
    r=row.get("result",row)
    return r.get("complete_cycle_PASS") is True and r.get("J") is not None

def ordered(rows):
    return sorted(rows,key=lambda r:(0,r.get("result",r)["J"],str(r.get("raw_id",""))) if complete(r)
        else (1,tuple(-x for x in evidence_rank(r)),str(r.get("raw_id",""))))

def feedback(method,rows):
    if method not in METHODS or any(r.get("method",method)!=method for r in rows):raise ValueError("own_method_only")
    ranked=ordered(rows);best=next((r for r in ranked if complete(r)),None)
    items=[]
    for row in rows:
        r=row.get("result",row)
        items.append(dict(raw_id=row.get("raw_id"),selector=row.get("raw") or row.get("genotype"),
            category=r.get("category"),first_stop=r.get("first_stop") or r.get("diagnostic_first_stop"),
            incomplete_rank=list(evidence_rank(row)),duplicate_of=r.get("duplicate_of"),
            measured_collision=r.get("first_measured_collision"),M=r.get("M") if complete(row) else None,
            J=r.get("J") if complete(row) else None,missing="Null/rank -1 means evidence absent, never inferred."))
    return dict(version=SELECTION_VERSION,method=method,best=best if best else None,outcomes=items,
        incomplete_order=[r.get("raw_id") for r in ranked if not complete(r)],
        interpretation="Lexicographic diagnostic ordering: necessary checks passed, completed tasks, reached phase. Not J or proof of feasibility. A colliding branch is not a universal layout rejection; timeout/search exhaustion is inconclusive. Categories stay visible and are not scalar penalties.")

def propose(method,seed,index,generation=0,parents=None):
    if method not in ("random","ga"):raise ValueError("algorithm_method")
    rng=random.Random(int(hashlib.sha256(f"{VERSION}:{method}:{seed}:{generation}:{index}".encode()).hexdigest(),16))
    orders=[r["order_id"] for r in old.inputs()[1]["records"]]
    trace=dict(version=SELECTION_VERSION,selection=False,crossover=False,mutation=False,parents=[],contestants=[],changed_resources=[],elitism=False)
    if method=="random" or generation==0:
        raw=dict(version=VERSION,genes=[rng.random() for _ in range(21)],order_id=rng.choice(orders))
    else:
        if len(parents or [])!=10:raise ValueError("previous_ten_required")
        def select():
            contestants=rng.sample(parents,3);chosen=ordered(contestants)[0]
            trace["contestants"].append([r["raw_id"] for r in contestants]);trace["parents"].append(chosen["raw_id"])
            return chosen
        a,b=select(),select();raw=copy.deepcopy(a["raw"]);trace.update(selection=True,crossover=True,mutation=True,
            mode="complete_J_else_lexicographic_necessary_progress; crossover allowed without J, rank is not an objective")
        for j,name in enumerate(SOURCES):
            k=3*j;alpha=rng.random()
            for d in (0,1):raw["genes"][k+d]=alpha*a["raw"]["genes"][k+d]+(1-alpha)*b["raw"]["genes"][k+d]
            aa,bb=a["raw"]["genes"][k+2],b["raw"]["genes"][k+2]
            raw["genes"][k+2]=(aa+(1-alpha)*((bb-aa+.5)%1-.5))%1.
            if rng.random()<.3:
                for d in (0,1):
                    x=raw["genes"][k+d];raw["genes"][k+d]=rng.uniform(max(0.,x-.1),min(math.nextafter(1.,0.),x+.1))
                raw["genes"][k+2]=(raw["genes"][k+2]+rng.uniform(-.1,.1))%1.;trace["changed_resources"].append(name)
        raw["order_id"]=rng.choice([a["raw"]["order_id"],b["raw"]["order_id"]])
        if rng.random()<.2:raw["order_id"]=rng.choice(orders)
    return dict(raw_id=index,method=method,generation=generation,raw=parse(raw),operator_trace=trace,proposal_consumed=True,repairs=0,resamples=0)

def schema():
    return dict(type="object",properties=dict(candidates=dict(type="array",items=dict(type="object",properties=dict(
        version=dict(type="string"),genes=dict(type="array",items=dict(type="number")),order_id=dict(type="string")),
        required=["version","genes","order_id"]))),required=["candidates"])

def prompt(method,generation=0,prior=None):
    if method not in ("base","rcp"):raise ValueError("VLM_method")
    context=dict(contract=contract(),catalog=old.world.catalog(),local_task_frames=local_frames(),
        footprints={n:[vars(b) for b in boxes] for n,boxes in old.inputs()[0].footprints})
    # local_frames contains local TCP offsets and fixed Z only, no nominal source XY/yaw.
    text=("Generate exactly six selectors {version,genes,order_id} in candidates. version="+VERSION+
        ". Exactly 21 finite genes in [0,1), seven source triplets [u,v,a]. Sources XY/yaw and all 22 orders are free. "
        "The three reference poses are fixed constants, not genes. Same decoder and original preflight for all methods. "
        "No repairs or replacement: invalids, duplicates and API errors consume slots. M/J only after complete continuous replay PASS. "
        "Necessary reachability is not IK or collision feasibility. Diagnostic rank of incompletes is separate from J. ")
    text+=("Start without any supplied source layout or genotype. " if generation==0 else
        "Use only your own observed outcomes below; propose six distinct new genotypes, retain the observed failure categories. ")
    text+="\n"+json.dumps(context,sort_keys=True,separators=(",",":"))+"\nOWN_FEEDBACK\n"+json.dumps(prior,sort_keys=True,separators=(",",":"))
    if method=="rcp":
        text+=START+json.dumps(old.reach.fan.model()["profile"],sort_keys=True,separators=(",",":"))+END
    return text

def strip_rcp(text):return text.split(START)[0]+text.split(END)[1]
