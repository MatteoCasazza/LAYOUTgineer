"""Versioned RCP-only prompt integration. Existing preflight is unchanged."""
import copy
import hashlib
import json
from thesis.proposers import ur5e_rcp_context_v3 as previous
from thesis.proposers import ur5e_constraint_card_v4_proposed as card
VERSION = 'case2_RCP_v4_visible_UR5e_P3_P6_card'
BEGIN = 'CASE2_UR5e_P3_P6_CARD_V4_BEGIN\n'
END = '\nCASE2_UR5e_P3_P6_CARD_V4_END\n\n'


def replace_block(prompt):
    if prompt.count(previous.START) != 1 or prompt.count(previous.END) != 1 or BEGIN in prompt:
        raise ValueError('one_v3_source_prompt_required')
    before, rest = prompt.split(previous.START)
    raw, after = rest.split(previous.END)
    block = json.loads(raw)
    suffix = '\n\n' + previous.text()
    if block.get('version') != previous.VERSION or not block['capability_summary'].endswith(suffix):
        raise ValueError('verified_v3_summary_required')
    updated = copy.deepcopy(block)
    updated['version'] = VERSION
    updated['capability_summary'] = block['capability_summary'][:-len(suffix)]
    updated['visible_UR5e_card'] = {'version': card.VERSION, 'sha256': hashlib.sha256(card.text().encode()).hexdigest(),
        'location': 'plain text at prompt start; exact same model/frame data below',
        'scope': 'algebraic reduction for current fixed-height frames, not bitwise gate equivalence; rounded radii are guidance only'}
    return BEGIN + card.text() + END + before + previous.START + json.dumps(updated,sort_keys=True,separators=(',',':')) + previous.END + after


def verify_delta(source, proposed):
    if proposed != replace_block(source):
        raise ValueError('v4_prompt_delta_integrity')
    return True
