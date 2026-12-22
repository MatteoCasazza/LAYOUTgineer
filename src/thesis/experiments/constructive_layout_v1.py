"""Common opt-in 30-gene/22-order constructive layout decoder. No API/physics."""
import copy,math,time,json,hashlib
from functools import lru_cache
from thesis.experiments import free_footprint_transport_v1 as geo
from thesis.experiments import relative_layout_protocol_v2 as previous
from thesis.experiments import case2_vlm_protocol_v2 as world
from thesis.experiments import case2_layout_sampling_v2 as contained
from thesis.experiments import case2_pilot_v1 as pilot
from thesis.benchmarks.case2_candidate import RESOURCES,PlanarPose
from thesis.benchmarks.case2_domain import _world_corners,load_case2_domain_definition
from thesis.benchmarks.case2_cycle_candidate import fingerprint
from thesis.benchmarks import seven_pregrasp_preflight_v3 as reach
VERSION="constructive_free_footprint_layout_v1"
PLACEMENT_ORDER=("UR5e_base","Fanuc_base","assembly_fixture",*("source_P"+str(i) for i in range(1,8)))
METHODS=("random","ga","base","rcp")

@lru_cache(maxsize=1)
def inputs():return load_case2_domain_definition(),world.catalog()

def contract():
    d,c=inputs()
    return dict(version=VERSION,dimensions=30,genes_resource_order=list(RESOURCES),placement_order=list(PLACEMENT_ORDER),placement_order_sha256=fingerprint(PLACEMENT_ORDER),gene_interval="all finite representable real values 0 <= g < 1; no grid/quantization",orders=22,catalog_sha256=world.CATALOG_SHA256,table_bounds=d.table_bounds,methods=list(METHODS),geometry_version=geo.VERSION,caps=geo.CAPS,inversion_iterations=96,source_frame="assigned robot base",fixture_frame="base midpoint XY, Fanuc yaw",yaw="full rotation, relative for source/fixture",repair=False,resampling=False,backtracking=False,nominal_seed=False,gate=reach.VERSION,numerics="exact rational geometry of rotated binary-float inputs, final float point checked by original domain; no snap/buffer/epsilon",zero_area="retained but not sampled; not a physical impossibility",distribution="conditional area-uniform per resource/yaw, not uniform over complete layouts")

def parse(raw):
    raw=world.json_value(raw);world.v1.exact(raw,("version","genes","order_id"),"constructive_selector")
    if raw["version"]!=VERSION:raise ValueError("constructive_version")
    if type(raw["genes"]) is not list or len(raw["genes"])!=30 or any(type(x) not in (int,float) or not math.isfinite(x) or not 0<=x<1 for x in raw["genes"]):raise ValueError("thirty_finite_genes_[0,1)")
    if raw["order_id"] not in {r["order_id"] for r in inputs()[1]["records"]}:raise ValueError("order_id")
    return copy.deepcopy(raw)

def response_schema():
    # Local parser enforces strict '<1'; API upper bound is intentionally inclusive.
    return dict(type="object",properties=dict(version=dict(type="string",enum=[VERSION]),genes=dict(type="array",minItems=30,maxItems=30,items=dict(type="number",minimum=0,maximum=1)),order_id=dict(type="string",enum=[r["order_id"] for r in inputs()[1]["records"]])),required=["version","genes","order_id"],additionalProperties=False)

def frame(name,layout):
    if name.endswith("_base"):return (0.,0.,0.)
    if name=="assembly_fixture":
        a,b=layout["UR5e_base"],layout["Fanuc_base"]
        return ((a["x"]+b["x"])/2,(a["y"]+b["y"])/2,b["yaw"])
    robot=inputs()[1]["allocation"][name.removeprefix("source_")]["robot"];b=layout[robot+"_base"]
    return b["x"],b["y"],b["yaw"]

def to_local(point,F):return previous.prior.rotate(point[0]-F[0],point[1]-F[1],-F[2])
def to_world(point,F):
    x,y=previous.prior.rotate(*point,F[2]);return x+F[0],y+F[1]

def decode(raw,method="random",raw_id=None,caps=None):
    if method not in METHODS:raise ValueError("method")
    tick=time.perf_counter();trace=[];layout={};relative={};definition,catalog=inputs();footprints=dict(definition.footprints)
    try:raw_hash=fingerprint(raw);saved_raw=copy.deepcopy(raw)
    except (ValueError,TypeError):
        saved_raw=dict(non_JSON_input_repr=repr(raw));raw_hash=hashlib.sha256(repr(raw).encode()).hexdigest()
    result=dict(version=VERSION,raw_id=raw_id,raw=saved_raw,raw_sha256=raw_hash,placement_order=list(PLACEMENT_ORDER),trace=trace,layout={name:None for name in RESOURCES},candidate=None,candidate_sha256=None,domain=None,category="input_invalid",failure=None,operations=dict(placements=0,edge_pairs=0),wall_s=None)
    try:selector=parse(raw)
    except (ValueError,TypeError) as exc:
        result.update(failure=str(exc),wall_s=time.perf_counter()-tick);return result
    genes={n:selector["genes"][3*i:3*i+3] for i,n in enumerate(RESOURCES)}
    name=None
    try:
        for name in PLACEMENT_ORDER:
            F=frame(name,layout);u,v,a=genes[name];delta=2*math.pi*a-math.pi;yaw=previous.prior.wrap(F[2]+delta)
            entry=dict(resource=name,genes=genes[name],frame=list(F),yaw_world=yaw,obstacle_steps=[],free_region=None);trace.append(entry)
            if name not in footprints:raise geo.NumericalUnresolved("footprint_unavailable:"+name)
            x0,x1,y0,y1=contained.translation_intervals(name,yaw,definition)
            if x1<x0 or y1<y0:
                result.update(category="free_space_empty",failure=name+":no_contained_origin");break
            if x1==x0 or y1==y0:
                result.update(category="free_space_zero_area",failure=name+":zero_containment_area");break
            container=[to_local(p,F) for p in ((x0,y0),(x1,y0),(x1,y1),(x0,y1))]
            moving=[_world_corners(PlanarPose(0.,0.,yaw),box) for box in footprints[name]]
            obstacles=[]
            for fixed,pose in layout.items():
                for fixed_box in footprints[fixed]:
                    corners=_world_corners(PlanarPose(**pose),fixed_box)
                    for mobile in moving:
                        polygon=geo.hull([(geo.Q(fx)-geo.Q(mx),geo.Q(fy)-geo.Q(my)) for fx,fy in corners for mx,my in mobile])
                        # Rotation inputs are binary floats; preserve their exact rational values thereafter.
                        local=[to_local((float(x),float(y)),F) for x,y in polygon]
                        obstacles.append(local);entry["obstacle_steps"].append(dict(pair=[name,fixed],component_index=len(obstacles)-1,polygon=geo.serial(geo.hull(local))))
            region=geo.decompose(container,obstacles,caps);entry["free_region"]=region["trace"];result["operations"]["edge_pairs"]+=region["trace"]["edge_pairs"]
            if not region["area"]:
                result.update(category="free_space_zero_area" if region["trace"]["boundary_witnesses"] else "free_space_empty",failure=name+":no_positive_area");break
            point,selection=geo.choose(region,u,v);entry["selection"]=selection;entry["point_relative"]=list(point)
            x,y=to_world(point,F);pose=dict(x=x,y=y,yaw=yaw);entry["pose_world"]=pose
            layout[name]=pose;relative[name]=dict(x=point[0],y=point[1],yaw=delta);result["layout"][name]=pose;result["operations"]["placements"]+=1
        else:
            candidate=world.decode(dict(layout=layout,order_id=selector["order_id"]));domain=pilot.preflight(candidate,definition)
            result.update(candidate=candidate,candidate_sha256=fingerprint(candidate),domain=domain,category="constructed" if domain["in_domain"] else "construction_domain_mismatch",failure=None if domain["in_domain"] else domain["failure_details"])
    except (geo.NumericalUnresolved,ArithmeticError) as exc:
        result.update(category="construction_numeric_unresolved",failure=dict(resource=name,type=type(exc).__name__,reason=str(exc)))
    result.update(relative_poses=relative,wall_s=time.perf_counter()-tick)
    result["geometry_sha256"]=fingerprint(trace)
    return result

def gate(raw,method="random",raw_id=None):
    decoded=decode(raw,method,raw_id);cert=reach.check(decoded["candidate"]) if decoded["category"]=="constructed" else None
    return dict(decoded=decoded,preflight=cert,admitted=bool(cert and cert["decision"]=="not_excluded"),scope="Necessary admission, not physics feasibility")

def mutation(raw,replacements):
    out=parse(raw)
    for i,value in replacements.items():
        if type(i) is not int or not 0<=i<30:raise ValueError("gene_index")
        out["genes"][i]=value
    return parse(out)

def crossover(a,b,alpha):
    a,b=parse(a),parse(b)
    if len(alpha)!=30 or any(type(x) not in (int,float) or not math.isfinite(x) or not 0<=x<=1 for x in alpha):raise ValueError("alpha")
    child=dict(a,genes=[w*x+(1-w)*y for w,x,y in zip(alpha,a["genes"],b["genes"])])
    return parse(child)


def consume_batch(text,method,expected=6):
    if method not in METHODS:raise ValueError("method")
    try:
        envelope=world.json_value(text);world.v1.exact(envelope,("candidates",),"batch")
        if not isinstance(envelope["candidates"],list):raise ValueError("candidates_array")
        entries=envelope["candidates"];error=None if len(entries)==expected else "batch_count_mismatch"
    except (ValueError,TypeError) as exc:
        entries=[];error=str(exc)
    rows=[];seen={}
    # Preserve excess responses too, rather than silently dropping a raw proposal.
    for i in range(max(expected,len(entries))):
        if i>=len(entries):rows.append(dict(raw_id=f"slot_{i}",category="missing_response",raw=None));continue
        row=decode(entries[i],method,raw_id=f"slot_{i}");key=row.get("candidate_sha256")
        row["duplicate_of"]=seen.get(key) if key else None
        if key:seen.setdefault(key,i)
        rows.append(row)
    return dict(raw_response_text=text,method=method,expected_slots=expected,raw_entries=len(entries),consumed=len(rows),error=error,slots=rows)
