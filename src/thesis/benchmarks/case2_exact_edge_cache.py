"""Task-local exact equivalence, including payload and passive robot; no rounding."""
import copy
import json
import math
import struct


def exact_bytes(value):
    def typed(x):
        if isinstance(x,float):
            if not math.isfinite(x):raise ValueError('Non-finite cache key')
            return ['float64',struct.pack('!d',x).hex()]
        if isinstance(x,dict):return ['dict',[[k,typed(v)] for k,v in sorted(x.items())]]
        if isinstance(x,(list,tuple)):return [type(x).__name__,[typed(v) for v in x]]
        if x is None or type(x) in (str,bool,int):return [type(x).__name__,x]
        if hasattr(x,'tolist'):return typed(x.tolist())
        raise TypeError('Unsupported exact cache key: '+type(x).__name__)
    return json.dumps(typed(value),separators=(',',':'),ensure_ascii=True).encode('ascii')


class ExactEdgeCache:
    """Only complete measured negatives or search+replay/event positives are stored.

    Cached positives still require fresh replay and tool events. The immutable
    context is scoped to one task in one backend scene; dynamic world is in state.
    Keys themselves are compared, never only a digest.
    """
    def __init__(self,context):
        self.context=exact_bytes(context);self.entries={}
        self.stats={'lookups':0,'hits':0,'saved_endpoint_checks':0,'saved_search_checks':0,
                    'saved_search_proposals':0,'saved_search_expansions':0,'source_wall_s_avoided_estimate':0.}
    def key(self,*,state,target,aux,permissions,work,context=None):
        return (self.context if context is None else exact_bytes(context),
                exact_bytes(state),exact_bytes(target),exact_bytes(aux),exact_bytes(permissions),exact_bytes(work))
    def get(self,key):
        self.stats['lookups']+=1;entry=self.entries.get(key)
        if entry is None:return None
        self.stats['hits']+=1
        for k,v in entry['savings'].items():self.stats[k]+=v
        return copy.deepcopy(entry)
    def put(self,key,row,source_visit):
        if not row.get('work_complete') or row.get('status') in ('timeout','running','incomplete'):return
        endpoint=row.get('endpoint');plan=row.get('search')
        if plan and any(t in str(plan.get('reason','')).lower() for t in ('wall_time','wall_guard','timeout')):return
        measured_negative=endpoint is not None and endpoint['status']=='collision'
        bounded_negative=plan is not None and plan['status']=='path_search_exhausted'
        verified_positive=row['status']=='pass' and row.get('replay',{}).get('status')=='pass'
        if not (measured_negative or bounded_negative or verified_positive):return
        self.entries[key]={'endpoint':copy.deepcopy(endpoint),'plan':copy.deepcopy(plan),
            'source_visit':source_visit,'savings':{
                'saved_endpoint_checks':int(endpoint is not None),
                'saved_search_checks':(row.get('search_cost') or {}).get('samples',0),
                'saved_search_proposals':row.get('proposals',0),'saved_search_expansions':row.get('expansions',0),
                'source_wall_s_avoided_estimate':row.get('search_wall_time_s',0.)}}
