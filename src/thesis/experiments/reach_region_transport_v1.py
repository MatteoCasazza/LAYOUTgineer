"""Vertical quantiles in polygon cells intersected with a circular annulus.
No tessellation, snapping, proposal retry or changes to physical tolerances.
"""
import math,warnings
from scipy.integrate import quad, IntegrationWarning
from thesis.experiments import free_footprint_transport_v1 as geo
VERSION="circular_free_region_transport_v1"
CAPS=dict(pieces=20000,connectivity_pairs=200000,inversion_iterations=64)
class Unresolved(geo.NumericalUnresolved):pass

def val(bound,x):
    if bound[0]=="line":return bound[1]*x+bound[2]
    _,cx,cy,r,sign=bound
    arg=r*r-(x-cx)**2
    if arg<0:
        if arg < -64*math.ulp(max(1.,r*r)):raise Unresolved("circle_outside_numeric_scope")
        arg=0.
    return cy+sign*math.sqrt(arg)

def circle(disk,sign):
    return ("circle",*disk,sign)

def roots(line,disk):
    m,b=line;cx,cy,r=disk
    # Solve in t=x-cx to reduce cancellation.
    k=m*cx+b-cy;A=1+m*m;B=2*m*k;C=k*k-r*r
    D=B*B-4*A*C
    if D<0:return []
    s=math.sqrt(D)
    if not s:return [cx-B/(2*A)]
    q=-.5*(B+math.copysign(s,B))
    return sorted([cx+q/A,cx+C/q])

def intervals(cell,x,outer,inner):
    lo=("line",*map(float,cell["low"]));hi=("line",*map(float,cell["high"]))
    lower=max((lo,circle(outer,-1)),key=lambda b:val(b,x))
    upper=min((hi,circle(outer,1)),key=lambda b:val(b,x))
    if val(upper,x)<=val(lower,x):return []
    if inner is None or not inner[0]-inner[2]<x<inner[0]+inner[2]:return [(lower,upper)]
    low,high=circle(inner,-1),circle(inner,1);out=[]
    end=min((upper,low),key=lambda b:val(b,x))
    if val(end,x)>val(lower,x):out.append((lower,end))
    start=max((lower,high),key=lambda b:val(b,x))
    if val(upper,x)>val(start,x):out.append((start,upper))
    return out

def integral(low,high,left,right):
    if right==left:return 0.,0.
    with warnings.catch_warnings():
        warnings.simplefilter("error",IntegrationWarning)
        try:
            width=right-left
            value,error=quad(lambda t:val(high,left+width*t)-val(low,left+width*t),0.,1.,epsabs=1e-13/width,epsrel=2e-11,limit=150)
            area,error=value*width,error*width
        except IntegrationWarning as exc:raise Unresolved("quadrature_unresolved:"+str(exc))
    if not math.isfinite(area) or area<0 or error>max(1e-12,abs(area)*1e-8):
        raise Unresolved("uncertified_numeric_area")
    return area,error

def intersect(region,outer,inner=None,trace_out=None):
    if outer[2]<=0:return dict(pieces=[],area=0.,trace=dict(components=[],area_m2=0.,reason="empty_reach_disk"))
    pieces=[];total_error=0.
    trace_out={} if trace_out is None else trace_out
    trace_out.update(version=VERSION,outer_disk=list(outer),excluded_inner_disk=list(inner) if inner else None,
        pieces=pieces,critical_intervals=[],components=None,calculation_complete=False)
    # Every polygon cell and every disconnected y section is retained.
    for cell_index,c in enumerate(region["cells"]):
        L=max(float(c["left"]),outer[0]-outer[2]);R=min(float(c["right"]),outer[0]+outer[2])
        if R<=L:continue
        xs={L,R}
        for disk in (outer,inner):
            if disk is None:continue
            xs.update(x for x in (disk[0]-disk[2],disk[0]+disk[2]) if L<x<R)
            for line in (tuple(map(float,c["low"])),tuple(map(float,c["high"]))):
                xs.update(x for x in roots(line,disk) if L<x<R)
        xs=sorted(xs)
        for a,b in zip(xs,xs[1:]):
            mid=(a+b)/2
            # Adjacent representable critical points are retained as a slab;
            # its bounded quadrature still accounts for the full width.
            sections=intervals(c,mid,outer,inner)
            trace_out["critical_intervals"].append(dict(left=a,right=b,polygon_cell=cell_index,free_sections=len(sections)))
            for low,high in sections:
                area,error=integral(low,high,a,b)
                if area<=0:raise Unresolved("nonpositive_curved_cell")
                pieces.append(dict(left=a,right=b,low=low,high=high,area=area,area_error_m2=error,polygon_cell=cell_index))
                total_error+=error
                if len(pieces)>CAPS["pieces"]:raise Unresolved("curved_cell_cap")
    parent=list(range(len(pieces)))
    def find(i):
        while parent[i]!=i:i=parent[i]
        return i
    # Curved cells are connected at a shared vertical boundary; zero-width
    # contacts are recorded, never inflated by a geometry epsilon.
    comparisons=0
    for i,a in enumerate(pieces):
        for j in range(i):
            comparisons+=1
            if comparisons>CAPS["connectivity_pairs"]:raise Unresolved("connectivity_pair_cap")
            b=pieces[j]
            if a["left"]!=b["right"] and b["left"]!=a["right"]:continue
            x=a["left"] if a["left"]==b["right"] else a["right"]
            if max(val(a["low"],x),val(b["low"],x))<=min(val(a["high"],x),val(b["high"],x)):
                parent[find(i)]=find(j)
    groups={}
    for i in range(len(pieces)):groups.setdefault(find(i),[]).append(i)
    area=math.fsum(p["area"] for p in pieces)
    trace_out.update(components=list(groups.values()),area_m2=area,estimated_area_error_m2=total_error,
        connectivity_comparisons=comparisons,calculation_complete=True,
        zero_area="Not sampled; no global physical impossibility claim.",
        numerics="Analytic circle boundaries, bounded quadrature with error estimate, fixed 64-step inversion; no polygonal reach approximation.")
    return dict(pieces=pieces,area=area,trace=trace_out)

def choose(region,u,v):
    if not region["area"]:raise Unresolved("empty_curved_region")
    goal=u*region["area"];prefix=0.;chosen=None
    for i,p in enumerate(region["pieces"]):
        if goal<prefix+p["area"]:
            chosen=i;break
        prefix+=p["area"]
    if chosen is None:raise Unresolved("curved_quantile_roundoff")
    p=region["pieces"][chosen];wanted=goal-prefix;a,b=p["left"],p["right"]
    for _ in range(CAPS["inversion_iterations"]):
        mid=(a+b)/2
        if integral(p["low"],p["high"],p["left"],mid)[0]<wanted:a=mid
        else:b=mid
    x=p["left"] if wanted==0 else (a+b)/2
    lo,hi=val(p["low"],x),val(p["high"],x)
    if hi<=lo:raise Unresolved("zero_selected_curved_section")
    y=lo+v*(hi-lo)
    return (x,y),dict(piece=chosen,component=next(i for i,c in enumerate(region["trace"]["components"]) if chosen in c),
        quantiles=[u,v],inversion_iterations=CAPS["inversion_iterations"])
