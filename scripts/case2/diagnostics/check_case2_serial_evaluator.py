"""Bounded Case2Evaluator DIRECT smoke; preserve the candidate's exact batches."""
import argparse
from dataclasses import asdict
import hashlib
import json
from pathlib import Path
import re
import subprocess
import sys
import time

ROOT=Path(__file__).resolve().parents[3]
sys.path.insert(0,str(ROOT/'src'))
from thesis.benchmarks.case2_evaluator import Case2Evaluator
from thesis.benchmarks.case2_pybullet_batch_validator import MotionBudget
from thesis.benchmarks.case2_single_task_evaluator import CandidateBudget
from thesis.benchmarks.case2_timing_profile import load_timing_profile


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--candidate',type=Path)
    p.add_argument('--output',type=Path,default=ROOT/'results/case2/serial_evaluator/direct_smoke_report.json')
    p.add_argument('--timing-profile',type=Path,default=ROOT/'src/thesis/configs/case2_timing_profile_v1.json')
    p.add_argument('--task-wall-time-s',type=float,default=10.)
    p.add_argument('--candidate-wall-time-s',type=float,default=20.)
    p.add_argument('--max-ik-trials',type=int,default=12)
    p.add_argument('--max-trials-per-endpoint',type=int,default=2)
    p.add_argument('--max-segments',type=int,default=2)
    p.add_argument('--max-samples',type=int,default=128)
    p.add_argument('--max-cad-verifications',type=int,default=8)
    p.add_argument('--candidate-max-ik-trials',type=int,default=84)
    p.add_argument('--candidate-max-segments',type=int,default=14)
    p.add_argument('--candidate-max-samples',type=int,default=896)
    p.add_argument('--candidate-max-cad-verifications',type=int,default=56)
    args=p.parse_args()
    output=args.output.resolve()
    if not output.is_relative_to(ROOT/'results') or subprocess.run(['git','check-ignore','-q',str(output)],cwd=ROOT).returncode:
        p.error('Output must be a git-ignored path under results/')
    if args.candidate:
        candidate=json.loads(args.candidate.read_text(encoding='utf-8'))
    else:
        candidate=json.loads(re.search(r'```json\s*\n(.*?)\n```',(ROOT/'docs/case2/evaluator_contract_v1.md').read_text(encoding='utf-8'),re.S).group(1))
    task=MotionBudget(max_wall_time_s=args.task_wall_time_s,max_ik_trials=args.max_ik_trials,
        max_trials_per_endpoint=args.max_trials_per_endpoint,max_segments=args.max_segments,
        max_samples=args.max_samples,max_cad_verifications=args.max_cad_verifications,progress_every_samples=16)
    total=CandidateBudget(max_wall_time_s=args.candidate_wall_time_s,max_ik_trials=args.candidate_max_ik_trials,
        max_segments=args.candidate_max_segments,max_samples=args.candidate_max_samples,max_cad_verifications=args.candidate_max_cad_verifications)
    paths=subprocess.check_output(['git','ls-files','--cached','--others','--exclude-standard','--','assets','src','scripts','tests','docs'],cwd=ROOT,text=True).splitlines()
    hashes={s:hashlib.sha256((ROOT/s).read_bytes()).hexdigest() for s in sorted(set(paths)) if (ROOT/s).is_file()}
    started=time.perf_counter()
    result=Case2Evaluator(task_budget=task,candidate_budget=total,timing_profile=load_timing_profile(args.timing_profile)).evaluate(candidate)
    changed=[s for s,h in hashes.items() if hashlib.sha256((ROOT/s).read_bytes()).hexdigest()!=h]
    report={'scope':'actual_candidate_batches_preserved_DIRECT_smoke','candidate_input':candidate,'evaluation':result,
        'protected_inputs_audit':{'file_count':len(hashes),'sha256_before':hashes,'changed_paths':changed,'unchanged':not changed},
        'wall_time_including_audit_s':time.perf_counter()-started}
    assert not changed
    output.parent.mkdir(parents=True,exist_ok=True)
    output.write_text(json.dumps(report,indent=2,allow_nan=False),encoding='utf-8')
    print(json.dumps({'report':str(output),'status':result['evaluation_status'],'failure_reasons':result['failure_reasons'],
        'computation':result['computation'],'inventory':result['inventory'],'cycle_time_s':result['cycle_time_s'],'J':result['J']},sort_keys=True),flush=True)


if __name__=='__main__':main()
