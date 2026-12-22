"""Exact-rational vertical decomposition of binary-float polygon inputs. No scene."""
import math
from fractions import Fraction as Q
VERSION="free_footprint_rational_transport_v1"
CAPS=dict(edge_pairs=20000,slabs=2000,cells=20000)
class NumericalUnresolved(Exception):pass

def hull(points):
    points=sorted(set(tuple(Q(v) for v in p) for p in points))
    def cross(o,a,b):return (a[0]-o[0])*(b[1]-o[1])-(a[1]-o[1])*(b[0]-o[0])
    def half(items):
        out=[]
        for p in items:
            while len(out)>=2 and cross(out[-2],out[-1],p)<=0:out.pop()
            out.append(p)
        return out
    if len(points)<3:raise NumericalUnresolved("degenerate_polygon")
    result=half(points)[:-1]+half(points[::-1])[:-1]
    if len(result)<3:raise NumericalUnresolved("degenerate_polygon")
    return result

def edges(poly):
    out=[]
    for a,b in zip(poly,poly[1:]+poly[:1]):
        if a[0]!=b[0]:
            m=(b[1]-a[1])/(b[0]-a[0]);out.append((min(a[0],b[0]),max(a[0],b[0]),m,a[1]-m*a[0]))
    return out

def value(line,x):return line[0]*x+line[1]
def section(poly_edges,x):
    lines=sorted(((e[2],e[3]) for e in poly_edges if e[0]<x<e[1]),key=lambda l:value(l,x))
    return (lines[0],lines[-1]) if len(lines)>=2 else None

def inside(point,poly,strict=False):
    products=[(b[0]-a[0])*(point[1]-a[1])-(b[1]-a[1])*(point[0]-a[0]) for a,b in zip(poly,poly[1:]+poly[:1])]
    return all(v>0 if strict else v>=0 for v in products)

def serial(poly):return [[str(x),str(y)] for x,y in poly]

def decompose(container,obstacles,caps=None):
    caps=CAPS if caps is None else caps
    container=hull(container);obstacles=[hull(p) for p in obstacles]
    polygons=[container]+obstacles;E=[edges(p) for p in polygons];all_edges=[e for group in E for e in group]
    xmin=min(p[0] for p in container);xmax=max(p[0] for p in container)
    xs={p[0] for poly in polygons for p in poly if xmin<=p[0]<=xmax};pairs=0;intersections=[]
    for i,a in enumerate(all_edges):
        for b in all_edges[i+1:]:
            pairs+=1
            if pairs>caps["edge_pairs"]:raise NumericalUnresolved("edge_pair_cap")
            lo=max(xmin,a[0],b[0]);hi=min(xmax,a[1],b[1])
            if lo<hi and a[2]!=b[2]:
                x=(b[3]-a[3])/(a[2]-b[2])
                if lo<x<hi:xs.add(x);intersections.append((x,a[2]*x+a[3]))
    xs=sorted(xs)
    if len(xs)-1>caps["slabs"]:raise NumericalUnresolved("slab_cap")
    cells=[];slabs=[]
    for left,right in zip(xs,xs[1:]):
        x=(left+right)/2;bounds=section(E[0],x)
        if bounds is None:continue
        low,high=bounds;blocked=[]
        for group in E[1:]:
            s=section(group,x)
            if s is None:continue
            a=max((low,s[0]),key=lambda l:value(l,x));b=min((high,s[1]),key=lambda l:value(l,x))
            if value(a,x)<value(b,x):blocked.append((a,b))
        blocked.sort(key=lambda p:(value(p[0],x),value(p[1],x)))
        merged=[]
        for a,b in blocked:
            if merged and value(a,x)<=value(merged[-1][1],x):
                if value(b,x)>value(merged[-1][1],x):merged[-1]=(merged[-1][0],b)
            else:merged.append((a,b))
        cursor=low;free=[]
        for a,b in merged:
            if value(a,x)>value(cursor,x):free.append((cursor,a))
            cursor=b
        if value(cursor,x)<value(high,x):free.append((cursor,high))
        ids=[]
        for a,b in free:
            area=((value(b,left)-value(a,left))+(value(b,right)-value(a,right)))*(right-left)/2
            if area<=0:raise NumericalUnresolved("nonpositive_free_cell")
            ids.append(len(cells));cells.append(dict(left=left,right=right,low=a,high=b,area=area))
            if len(cells)>caps["cells"]:raise NumericalUnresolved("cell_cap")
        slabs.append(ids)
    parent=list(range(len(cells)))
    def find(i):
        while parent[i]!=i:i=parent[i]
        return i
    for a_ids,b_ids in zip(slabs,slabs[1:]):
        for i in a_ids:
            for j in b_ids:
                a,b=cells[i],cells[j]
                if a["right"]==b["left"]:
                    x=a["right"]
                    if max(value(a["low"],x),value(b["low"],x))<=min(value(a["high"],x),value(b["high"],x)):parent[find(j)]=find(i)
    groups={}
    for i in range(len(cells)):groups.setdefault(find(i),[]).append(i)
    components=list(groups.values());area=sum((c["area"] for c in cells),Q(0));boundary=[]
    if not area:
        points=[p for poly in polygons for p in poly]+intersections+[(x,e[2]*x+e[3]) for x in xs for e in all_edges if e[0]<=x<=e[1]]
        for p in points:
            if inside(p,container) and not any(inside(p,o,strict=True) for o in obstacles):boundary.append([str(p[0]),str(p[1])])
    trace=dict(container=serial(container),obstacles=[serial(p) for p in obstacles],
        cells=[dict(left=str(c["left"]),right=str(c["right"]),low=[str(z) for z in c["low"]],high=[str(z) for z in c["high"]],area=str(c["area"])) for c in cells],
        components=components,area_exact=str(area),area_m2=float(area),edge_pairs=pairs,slabs=len(slabs),boundary_witnesses=boundary,
        lower_dimensional_geometry="input polygons and exact arrangement retained; zero-area sets not sampled")
    return dict(cells=cells,slabs=slabs,area=area,trace=trace)

def choose(region,u,v):
    if not region["area"]:raise NumericalUnresolved("zero_area_transport")
    goal=Q(u)*region["area"];prefix=Q(0);selected=None
    for ids in region["slabs"]:
        area=sum((region["cells"][i]["area"] for i in ids),Q(0))
        if area and goal<prefix+area:selected=(ids,goal-prefix,area);break
        prefix+=area
    if selected is None:raise NumericalUnresolved("area_selection")
    ids,wanted,area=selected;c=region["cells"][ids[0]];left,right=c["left"],c["right"];width=right-left
    # Fixed 96 rational bisections, no geometric epsilon or point retry.
    L=sum((value(region["cells"][i]["high"],left)-value(region["cells"][i]["low"],left) for i in ids),Q(0))
    R=sum((value(region["cells"][i]["high"],right)-value(region["cells"][i]["low"],right) for i in ids),Q(0));slope=(R-L)/width
    a,b=Q(0),width
    for _ in range(96):
        mid=(a+b)/2;acc=L*mid+slope*mid*mid/2
        if acc<wanted:a=mid
        else:b=mid
    t=(a+b)/2 if wanted else Q(0);x=left+t
    lengths=[value(region["cells"][i]["high"],x)-value(region["cells"][i]["low"],x) for i in ids];total=sum(lengths,Q(0))
    if total<=0:raise NumericalUnresolved("zero_length_selected_section")
    offset=Q(v)*total;prefix=Q(0)
    for i,length in zip(ids,lengths):
        if length and offset<prefix+length:
            y=value(region["cells"][i]["low"],x)+offset-prefix
            point=(float(x),float(y))
            if not all(math.isfinite(z) for z in point):raise NumericalUnresolved("nonfinite_transport")
            return point,dict(cell=i,x_exact=str(x),y_exact=str(y),inversion_iterations=96)
        prefix+=length
    raise NumericalUnresolved("section_selection")
