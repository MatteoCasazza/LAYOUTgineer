"""Shared opt-in facade for future Random/GA/Base/RCP, historical defaults unchanged."""
from contextlib import contextmanager,ExitStack
from unittest.mock import patch
import ur5e_protocol_v2 as previous
from thesis.benchmarks import case2_reachability_preflight_v1 as historical
from thesis.benchmarks import seven_pregrasp_preflight_v3 as reach
METHODS=previous.METHODS
VERSION='case2_common_seven_pre_grasp_protocol_v3'
_original_feedback=previous.certificate_feedback


@contextmanager
def binding():
    import pilot_v1 as pilot
    with previous.binding(),ExitStack() as stack:
        for name in ('check','rejection','verify_certificate'):
            stack.enter_context(patch.object(historical,name,getattr(reach,name)))
        stack.enter_context(patch.object(pilot,'preflight_contract',reach.contract))
        stack.enter_context(patch.object(previous,'certificate_feedback',feedback))
        yield


def gate(selector,method):
    if method not in METHODS:raise ValueError('unknown_method')
    from thesis.experiments import final2_generation
    with binding():return final2_generation.gate(selector)


def evaluate(candidate,method,evaluator):
    if method not in METHODS:raise ValueError('unknown_method')
    with binding():result=evaluator.evaluate(candidate)
    result['preflight_protocol']=reach.contract()
    return result


def feedback(certificate):
    result=_original_feedback(certificate)
    result['version']=VERSION+':feedback'
    result['margin_definition']='Signed mm: Fanuc (triangle radius + existing FK allowance - required J1/J6 distance); UR5e (available planar length - required lower bound for exact pose). Roundoff guards separate; shoulder discriminant only for UR5e.'
    for row,child in zip(result['checks'],certificate['checks']):
        row['robot']=child['robot']
    return result
