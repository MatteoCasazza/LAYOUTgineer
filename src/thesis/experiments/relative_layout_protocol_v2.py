"""Opt-in robot-relative Case 2 protocol; no historical defaults changed."""
import math
from functools import lru_cache
from thesis.experiments import relative_layout_domain_v1_proposed as prior
from thesis.experiments import case2_layout_sampling_v2 as table
from thesis.experiments import case2_vlm_protocol_v2 as world
from thesis.benchmarks.case2_candidate import RESOURCES
from thesis.benchmarks.case2_domain import load_case2_domain_definition
VERSION="robot_relative_layout_protocol_v2"
METHODS=prior.METHODS

@lru_cache(maxsize=1)
def specification():
    d=load_case2_domain_definition();x0,x1,y0,y1=d.table_bounds;D=math.hypot(x1-x0,y1-y0)
    return dict(version=VERSION,dimensions=30,orders=22,methods=METHODS,
        base_world_intervals=dict(x=[x0,x1],y=[y0,y1],yaw=[-math.pi,math.pi]),
        source_relative_intervals=dict(radius=[0,D],azimuth=[-math.pi,math.pi],yaw_relative=[-math.pi,math.pi]),
        guided_radius_intervals_m=dict(Fanuc=[.20,1.15],UR5e=[.20,.90]),
        radius_distribution="80% uniform guided interval, 20% uniform full radius; one gene inverse CDF, no extra draw",
        fixture_shared_intervals=dict(u=[-D,D],v=[-D,D],yaw_relative=[-math.pi,math.pi]),
        shared_frame="origin midpoint of base XY; axes Fanuc yaw; fixed world Z unchanged",
        containment="bases/fixture: oriented contained translations; sources: ray intersected with contained translations before radius inverse CDF; empty interval consumes slot",
        gates="unchanged domain then seven_pregrasp_preflight_v3; passing is not feasibility",
        repair=False,resampling=False,nominal_seed=False,
        evidence="112 isolated FK nodes; intervals are exploration priors, NOT certified reachable regions")

def decode(selector,method):
    if method not in METHODS:raise ValueError("method")
    if selector.get("version")!=VERSION:raise ValueError("version")
    converted=dict(selector,version=prior.VERSION)
    # Same exact fields, transformations, strict world decoder for all methods.
    result=prior.decode(converted)
    D=specification()["source_relative_intervals"]["radius"][1]
    for p in selector["bases"].values():
        if not -math.pi<=p["yaw"]<=math.pi:raise ValueError("base_yaw")
    for p in selector["sources"].values():
        if any(not -math.pi<=p[k]<=math.pi for k in ("azimuth","yaw_relative")):raise ValueError("source_angles")
    f=selector["fixture"]
    if not -D<=f["u"]<=D or not -D<=f["v"]<=D or not -math.pi<=f["yaw_relative"]<=math.pi:raise ValueError("fixture_bounds")
    return result

def ray_interval(origin,direction,box,radius):
    lo,hi=radius
    for o,v,a,b in zip(origin,direction,(box[0],box[2]),(box[1],box[3])):
        if v==0:
            if not a<=o<=b:return None
        else:
            left,right=sorted(((a-o)/v,(b-o)/v));lo=max(lo,left);hi=min(hi,right)
    return (lo,hi) if hi>lo else None

def radius_quantile(u,interval,guided):
    lo,hi=interval;g0=max(lo,guided[0]);g1=min(hi,guided[1])
    if g1<=g0:return lo+u*(hi-lo)
    if u<.8:return g0+(u/.8)*(g1-g0)
    return lo+((u-.8)/.2)*(hi-lo)

def generate(genes,order_id):
    if len(genes)!=30 or any(type(v) not in (int,float) or not math.isfinite(v) or not 0<=v<1 for v in genes):raise ValueError("30_unit_genes")
    definition=load_case2_domain_definition();layout={};g={name:genes[3*i:3*i+3] for i,name in enumerate(RESOURCES)}
    for name in ("UR5e_base","Fanuc_base","assembly_fixture"):
        ux,uy,ua=g[name];yaw=2*math.pi*ua-math.pi
        a,b,c,d=table.translation_intervals(name,yaw,definition)
        layout[name]=dict(x=a+ux*(b-a),y=c+uy*(d-c),yaw=yaw)
    selector=dict(version=VERSION,bases={r:layout[r+"_base"] for r in ("UR5e","Fanuc")},sources={},fixture={},order_id=order_id)
    D=specification()["source_relative_intervals"]["radius"][1]
    for task,allocation in world.catalog()["allocation"].items():
        robot=allocation["robot"];base=layout[robot+"_base"];ur,up,uy=g["source_"+task]
        phi=2*math.pi*up-math.pi;delta=2*math.pi*uy-math.pi;yaw=prior.wrap(base["yaw"]+delta)
        direction=prior.rotate(math.cos(phi),math.sin(phi),base["yaw"])
        interval=ray_interval((base["x"],base["y"]),direction,table.translation_intervals("source_"+task,yaw,definition),(0,D))
        if interval is None:raise ValueError("empty_containment_ray:"+task)
        r=radius_quantile(ur,interval,specification()["guided_radius_intervals_m"][robot])
        selector["sources"][task]=dict(radius=r,azimuth=phi,yaw_relative=delta)
    a,b=selector["bases"]["UR5e"],selector["bases"]["Fanuc"];f=layout["assembly_fixture"]
    u,v=prior.rotate(f["x"]-(a["x"]+b["x"])/2,f["y"]-(a["y"]+b["y"])/2,-b["yaw"])
    selector["fixture"]=dict(u=u,v=v,yaw_relative=prior.wrap(f["yaw"]-b["yaw"]))
    return selector
