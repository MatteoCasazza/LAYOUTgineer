"""Synthetic JSON checkpoint/RNG roundtrip; no API, physics or campaign resume.

Run from an explicit checkout with PYTHONPATH=<checkout>/src. Supply a NEW
output directory. This fixture is not a scientifically validated candidate.
"""
import argparse
import json
from pathlib import Path
from thesis.optimization.random_checkpoint import new_checkpoint,validate_checkpoint
from thesis.persistence.serialization import encode_rng,restore_rng
from thesis.persistence.atomic_io import atomic_result_json


def run(directory):
    directory=Path(directory);directory.mkdir(parents=True,exist_ok=False)
    state=new_checkpoint(budget=3,seed=7)
    rng=restore_rng(state['rng']);rng.gauss(0,1)  # exercise cached Gaussian state
    state.update(pending_candidate={'fixture_only':True,'x':rng.random()},
                 operation='candidate_pending',rng=encode_rng(rng))
    document=dict(fixture_only=True,checkpoint=state,M=None,A=None,J=None)
    path=directory/'fixture_checkpoint.json';atomic_result_json(path,document)
    loaded=json.loads(path.read_text(encoding='utf-8'))
    validated=validate_checkpoint(loaded['checkpoint'],budget=3,seed=7)
    restored=restore_rng(validated['rng'])
    expected=[rng.random(),rng.gauss(0,1),rng.randrange(100)]
    actual=[restored.random(),restored.gauss(0,1),restored.randrange(100)]
    if validated!=state or actual!=expected or any(loaded[k] is not None for k in ('M','A','J')):
        raise AssertionError('Fixture roundtrip differs')
    receipt=dict(fixture_only=True,restored_state_equal=True,next_draws_equal=True,
                 completed_evaluations=validated['completed_evaluations'],budget=validated['budget'],
                 provider_calls=0,native_calls=0,historical_resume=False)
    atomic_result_json(directory/'receipt.json',receipt)
    return receipt


def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('directory',type=Path)
    print(json.dumps(run(parser.parse_args().directory)))


if __name__=='__main__':main()
