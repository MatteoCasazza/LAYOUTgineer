"""Installed stdlib-only synthetic checkpoint example; not a robot experiment."""
import json
from pathlib import Path
from .persistence.atomic_io import atomic_result_json
from .persistence.serialization import encode_rng,restore_rng
from thesis.optimization.random_checkpoint import new_checkpoint,validate_checkpoint


def offline_checkpoint(directory):
    directory=Path(directory);directory.mkdir(parents=True,exist_ok=False)
    checkpoint=new_checkpoint(budget=3,seed=7);rng=restore_rng(checkpoint['rng']);rng.gauss(0,1)
    checkpoint.update(pending_candidate={'fixture_only':True,'x':rng.random()},operation='candidate_pending',rng=encode_rng(rng))
    path=directory/'checkpoint.json';atomic_result_json(path,dict(fixture_only=True,checkpoint=checkpoint,M=None,A=None,J=None))
    saved=json.loads(path.read_text('utf-8'));validated=validate_checkpoint(saved['checkpoint'],budget=3,seed=7)
    restored=restore_rng(validated['rng']);expected=[rng.random(),rng.gauss(0,1)];actual=[restored.random(),restored.gauss(0,1)]
    if checkpoint!=validated or expected!=actual:raise AssertionError('Fixture restoration differs')
    receipt=dict(fixture_only=True,state_equal=True,next_draws_equal=True,completed_evaluations=0,budget=3,
                 provider_calls=0,native_calls=0,scientific_result=False)
    atomic_result_json(directory/'receipt.json',receipt);return receipt
