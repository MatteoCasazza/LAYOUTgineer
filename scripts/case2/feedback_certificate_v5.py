"""Feedback v5: expose a saved necessary-reach certificate, without a new check."""
import copy
from pathlib import Path
import feedback_endpoint_v4 as previous
VERSION='case2_saved_reach_certificate_feedback_v5'
FIELDS=('version','decision','reason','task','phase','violated_condition','candidate_sha256','certificate_sha256',
 'parameters_m','rho_squared_m2','shoulder_discriminant_m2','z_m','available_length_m',
 'required_length_lower_bound_m','conservative_required_length_lower_bound_m','excess_m','roundoff_guard_m','roundoff_guard_m2','scope')


def enrich(arm,row,value,engine):
    result=previous.enrich(arm,row,value,engine)
    if row.get('category')!='reachability_rejected':return result
    result=copy.deepcopy(result)
    cert=result.get('reachability_certificate') or (row.get('first_witness') or {}).get('certificate')
    if not cert:
        result['reachability_certificate_missing']=True
        return result
    payload={k:v for k,v in cert.items() if k!='certificate_sha256'}
    if cert.get('certificate_sha256')!=engine.fingerprint(payload):raise ValueError('feedback_certificate_integrity')
    if cert.get('candidate_sha256')!=row.get('candidate_sha256'):raise ValueError('feedback_certificate_candidate')
    if cert.get('decision')!='certified_unreachable':raise ValueError('feedback_certificate_decision')
    result['first_witness']={**result.get('first_witness',{}),'task':cert.get('task'),'phase':cert.get('phase'),'reason':cert.get('reason')}
    result['failure_reasons']=list(dict.fromkeys([*result.get('failure_reasons',[]),cert['reason']]))
    result['reachability_certificate']={k:copy.deepcopy(cert[k]) for k in FIELDS if k in cert}
    return result
