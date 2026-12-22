"""Case2-only SAT with an ULP-scaled bound for roundoff at boundary contact.

No geometric clearance or fixed metric tolerance. Case1 keeps its own predicate.
"""
import math

VERSION="case2_sat_roundoff_v1"
ROUNDING_ULPS=8


def rectangles_overlap(corners_a,corners_b):
    """Strict interior overlap beyond the floating-point construction uncertainty.

    Shift both rectangles to a shared origin before unit-axis projection. Treat
    an interval overlap <= eight ULPs of the input coordinates/projections as
    numerical boundary contact. This covers the short rigid-transform and dot
    product arithmetic chain; it is not a millimetre-scale collision allowance.
    Positive overlaps larger than that bound remain blocking on every axis.
    """
    points=tuple(corners_a)+tuple(corners_b)
    if len(corners_a)!=4 or len(corners_b)!=4 or any(not math.isfinite(x) for p in points for x in p):
        raise ValueError("Case2 SAT requires two finite rectangles")
    origin=corners_a[0]
    a=tuple((x-origin[0],y-origin[1]) for x,y in corners_a)
    b=tuple((x-origin[0],y-origin[1]) for x,y in corners_b)
    input_ulp=max(math.ulp(x) for p in points for x in p)
    for polygon in (a,b):
        for other in (1,3):
            ex=polygon[other][0]-polygon[0][0];ey=polygon[other][1]-polygon[0][1]
            norm=math.hypot(ex,ey)
            if norm==0:raise ValueError("Case2 SAT degenerate rectangle")
            axis=(-ey/norm,ex/norm)
            pa=[math.fsum((x*axis[0],y*axis[1])) for x,y in a]
            pb=[math.fsum((x*axis[0],y*axis[1])) for x,y in b]
            overlap=min(max(pa),max(pb))-max(min(pa),min(pb))
            bound=ROUNDING_ULPS*max(input_ulp,*(math.ulp(v) for v in pa+pb))
            if overlap<=bound:return False
    return True
