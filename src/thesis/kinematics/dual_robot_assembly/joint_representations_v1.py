"""Finite exact joint lifts; bounded enumeration never silently drops targets."""
import itertools
import math

VERSION = 'case2_fanuc_equivalent_targets_v1'
PER_IK_QUOTA = 64
ENDPOINT_QUOTA = 1024


class RepresentationQuota(ValueError):
    def __init__(self, count, quota):
        self.count, self.quota = count, quota
        super().__init__('joint_representation_quota')


def equivalent_targets(q, reference, limits, quota=PER_IK_QUOTA):
    """Enumerate q+2k*pi in finite inclusive limits, sorted by L1 then q/k.

    Check cardinality before product materialization. If it exceeds quota,
    reject generation explicitly, rather than return a misleading subset.
    No angular epsilon, rounding, or modulo-based deduplication is used.
    """
    if len(q) != len(reference) or len(q) != len(limits) or type(quota) is not int or quota < 1:
        raise ValueError('invalid_joint_representation_inputs')
    if not all(math.isfinite(x) for x in reference):
        raise ValueError('finite_reference_required')
    ranges = []
    for value, bounds in zip(q, limits):
        lower, upper = bounds
        if not all(math.isfinite(x) for x in (value, lower, upper)) or lower > upper:
            raise ValueError('finite_ordered_joint_limits_required')
        # Include one neighbour on each side, then filter the computed float
        # itself. This preserves inclusive boundaries without an epsilon.
        first = math.ceil((lower-value)/math.tau)-1
        last = math.floor((upper-value)/math.tau)+1
        while first <= last and value+first*math.tau < lower:
            first += 1
        while first <= last and value+last*math.tau > upper:
            last -= 1
        ranges.append((value, first, last))
    count = math.prod(max(0, last-first+1) for _, first, last in ranges)
    if count > quota:
        raise RepresentationQuota(count, quota)
    axes = [[(value+k*math.tau, k) for k in range(first, last+1)]
            for value, first, last in ranges] if count else []
    if not count:
        return []
    unique = {}
    for product in itertools.product(*axes):
        values = tuple(x[0] for x in product)
        unique.setdefault(values, tuple(x[1] for x in product))
    rows = [{'joints_rad': list(values), 'turns': list(turns)} for values, turns in unique.items()]
    rows.sort(key=lambda row: (sum(abs(a-b) for a,b in zip(row['joints_rad'], reference)),
                               tuple(row['joints_rad']), tuple(row['turns'])))
    return rows
