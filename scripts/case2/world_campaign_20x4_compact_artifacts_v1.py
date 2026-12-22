"""Read-only compact WF20 tables/plots. No snapshot/copytree command."""
import argparse,json,sys
from pathlib import Path
from unittest.mock import patch
ROOT=Path(__file__).resolve().parents[2];sys.path[:0]=[str(ROOT/'src'),str(ROOT/'scripts/case2')]
import world_campaign_20x4_GA_selection_artifacts_v2 as prior
_BASE_COLLECT=prior.collect
from thesis.experiments import wf20_compact_schema_v1 as s
from thesis.experiments import wf20_compact_retention_v1 as retention
from thesis.experiments.wf20_compact_verify_v1 import verify_pack

def collect(root):
 root=Path(root).resolve();missing,_=retention.claims(root);original=prior.sha;proof=prior.complete_proof
 def sha(path):
  p=Path(path)
  return missing[str(p.resolve())] if not p.exists() and str(p.resolve()) in missing else original(p)
 def complete(output,row):
  if (root/'compact_storage'/output.relative_to(root)/'commit.json').exists():
   r,_=verify_pack(root,output)
   if r['row']!=row:raise ValueError('compact_row_binding')
   return dict(compact_proof=True)
  return proof(output,row)
 with patch.multiple(prior,VERSION=s.RUN_VERSION,sha=sha,complete_proof=complete):return _BASE_COLLECT(root)

def export(root,out,plots=True):
 # Reuse frozen formulas and plots; expose only export, never the historical snapshot.
 with patch.object(prior,'collect',collect):record=prior.export(root,out,plots=plots)
 record.update(version=s.VERSION+':analysis',adapter_sha256=s.sha(Path(__file__)),loss=s.LOSS)
 (Path(out)/'provenance.json').write_text(json.dumps(record,indent=2)+'\n',encoding='utf-8')
 return record

def main():
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('mode',choices=('verify','export'));p.add_argument('--root',required=True,type=Path);p.add_argument('--out',type=Path);p.add_argument('--no-plots',action='store_true');a=p.parse_args()
 if a.mode=='verify':m,r,c,v=collect(a.root);result=dict(status='PASS',sealed=len(r),methods=v,loss=s.LOSS)
 else:
  if a.out is None:p.error('--out required')
  result=export(a.root,a.out,not a.no_plots)
 print(json.dumps(result,indent=2))
if __name__=='__main__':main()
