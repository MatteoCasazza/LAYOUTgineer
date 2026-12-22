"""Explicit opt-in shared admission/feedback for new Case2 protocols only.

Single-process serial facade: Random, GA, Base and RCP all bind the SAME gate.
No historical module bytes, manifest or saved result are changed.
"""
import copy
from contextlib import contextmanager, ExitStack
from unittest.mock import patch
from thesis.benchmarks import case2_reachability_preflight_v1 as historical
from thesis.benchmarks import ur5e_preflight_v2 as reach
from thesis.benchmarks.case2_cycle_candidate import fingerprint
import feedback_certificate_v5 as previous_feedback

VERSION = 'case2_common_UR5e_preflight_protocol_v2'
FEEDBACK_VERSION = 'case2_task_signed_margin_feedback_v6'
METHODS = ('random','ga','base','rcp')
_previous_enrich = previous_feedback.enrich


def certificate_feedback(certificate):
    if certificate.get('decision') != 'certified_unreachable':
        raise ValueError('feedback_requires_certified_rejection')
    unsigned = {k:v for k,v in certificate.items() if k != 'certificate_sha256'}
    if fingerprint(unsigned) != certificate.get('certificate_sha256'):
        raise ValueError('feedback_certificate_integrity')
    children = certificate.get('checks', [certificate])
    for child in children:
        if fingerprint({k:v for k,v in child.items() if k != 'certificate_sha256'}) != child.get('certificate_sha256'):
            raise ValueError('feedback_child_certificate_integrity')
    return {'version': FEEDBACK_VERSION, 'category': 'reachability_rejected',
        'first_stop': {'task': certificate['task'], 'waypoint': certificate['phase'],
            'reason': certificate['reason']},
        'checks': [{'task': c['task'], 'waypoint': c['phase'],
            'decision': c['decision'], 'margin_mm': -1000*c['excess_m'],
            'violated_condition': c.get('violated_condition'),
            'shoulder_discriminant_m2': c['shoulder_discriminant_m2']}
            for c in children],
        'meaning': 'A necessary condition for the exact required endpoint in the pinned model is violated. Not a collision or a timeout/search-exhaustion claim. Passing the bound is not a feasibility certificate.',
        'margin_definition': 'available minus required lower bound, in mm; negative means planar deficit. Shoulder condition is separate.'}


def feedback(report):
    category = report.get('evaluation_status', report.get('category'))
    result = {'version': FEEDBACK_VERSION, 'category': category,
        'first_stop': copy.deepcopy(report.get('first_failure') or report.get('first_stop'))}
    if category == 'reachability_rejected':
        cert = report.get('reachability_preflight')
        if cert is None:
            return {**result, 'certificate_missing': True}
        if cert.get('candidate_sha256') != report.get('candidate_sha256', fingerprint(report['candidate']) if 'candidate' in report else None):
            raise ValueError('feedback_candidate_integrity')
        return certificate_feedback(cert)
    result['meaning'] = ('Measured colliding branch; does not by itself prove every layout path impossible.'
        if category in ('collision','collision_measured') else
        'Finite search or time limit is inconclusive; no impossibility certificate.'
        if category in ('search_inconclusive','timeout/incomplete','incomplete') else
        'Preserve the recorded outcome; absent diagnostics remain absent.')
    return result


def enrich(arm, row, value, engine):
    result = _previous_enrich(arm, row, value, engine)
    if row.get('category') == 'reachability_rejected':
        cert = value.get('reachability_certificate') or (value.get('first_witness') or {}).get('certificate') or (result.get('first_witness') or {}).get('certificate')
        if cert is None:
            result['necessary_reach_feedback'] = {'certificate_missing': True}
        else:
            result['necessary_reach_feedback'] = certificate_feedback(cert)
    return result


@contextmanager
def binding():
    import pilot_v1 as pilot
    # All existing gate consumers import this module or its functions at call time.
    # Scope is explicit, serial and temporary; historical invocation keeps v1.
    with ExitStack() as stack:
        for name in ('check','rejection','verify_certificate'):
            stack.enter_context(patch.object(historical, name, getattr(reach,name)))
        stack.enter_context(patch.object(pilot,'preflight_contract',reach.contract))
        stack.enter_context(patch.object(previous_feedback,'enrich',enrich))
        yield


def gate(selector, method):
    if method not in METHODS:
        raise ValueError('unknown_method')
    from thesis.experiments import final2_generation
    with binding():
        return final2_generation.gate(selector)


def evaluate(candidate, method, evaluator):
    if method not in METHODS:
        raise ValueError('unknown_method')
    with binding():
        result = evaluator.evaluate(candidate)
    result['preflight_protocol'] = reach.contract()
    return result


from thesis.experiments import exploratory_five_v1 as previous_model


class Protocol(previous_model.Protocol):
    """Loop facade: own feedback and common signed certificate details for Base/RCP."""
    __file__ = __file__
    def __init__(self, method, extract=None):
        if method not in METHODS:
            raise ValueError('unknown_method')
        super().__init__(method, extract)
        self.VERSION = VERSION + '_' + method

    def prompt(self, image_manifest, count, generation, prior=None):
        text = super().prompt(image_manifest, count, generation, prior)
        if self.method == 'rcp':
            from thesis.proposers import ur5e_rcp_context_v3 as rcp
            text = rcp.replace_block(rcp.previous.replace_block(text))
        return text

    def feedback(self, rows, top_k):
        if any(r.get('method', self.method) != self.method for r in rows):
            raise ValueError('feedback_cross_method_history')
        result = super().feedback(rows, top_k)
        result['schema'] = FEEDBACK_VERSION
        for item, row in zip(result['outcomes'], rows):
            if row.get('category') != 'reachability_rejected':
                continue
            value = self.extract(row) if self.extract else row
            cert = value.get('reachability_certificate') or (value.get('first_witness') or {}).get('certificate')
            if cert is None:
                item['necessary_reach_feedback'] = {'certificate_missing': True}
                continue
            detail = certificate_feedback(cert)
            item['necessary_reach_feedback'] = detail
            item['first_stop'] = detail['first_stop']
        return result
