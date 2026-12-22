"""Finite deterministic world-to-gene experiment. No API, solver or physical scene."""
import sys,copy,json,math,time,csv,argparse,hashlib,subprocess
from pathlib import Path
from unittest.mock import patch
ROOT=Path(__file__).resolve().parents[2];sys.path[:0]=[str(ROOT/'src'),str(ROOT/'scripts/case2')]
import vlm_self_incumbent_v2 as saved
from thesis.experiments import fixed_reach_layout_v1 as D
from thesis.benchmarks.case2_cycle_candidate import fingerprint
VERSION='offline_world_inverse_local_v1'
DEFAULT=ROOT/'results/case2/offline/world_inverse_local_v1_20261028'
XY_TOL=.001;YAW_TOL=.001;JUMP=.100


def guard():
 from google import genai
 import pybullet
 def no(*a,**kw):raise RuntimeError('No API/IK/physics allowed in offline inverse experiment')
 genai.Client=no
 for n in ('connect','loadURDF','calculateInverseKinematics','stepSimulation'):setattr(pybullet,n,no)


def read(p):return json.loads(Path(p).read_bytes())
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def put(p,v):
 p=Path(p);p.parent.mkdir(parents=True,exist_ok=True)
 if p.exists():raise ValueError('immutable_output_exists:'+str(p))
 p.write_text(json.dumps(v,sort_keys=True,indent=2,allow_nan=False),encoding='utf-8')
def unwrap(p):
 v=read(p)
 if 'payload' in v and 'sha256' in v:
  if fingerprint(v['payload'])!=v['sha256']:raise ValueError('seal_changed:'+str(p))
  return v['payload']
 return v

def yawdiff(a,b):return (a-b+math.pi)%(2*math.pi)-math.pi

def metric(obtained,desired,target):
 if not obtained or any(n not in obtained for n in D.SOURCES):return None
 rows=[dict(resource=n,dx=obtained[n]['x']-desired[n]['x'],dy=obtained[n]['y']-desired[n]['y'],dyaw=yawdiff(obtained[n]['yaw'],desired[n]['yaw'])) for n in D.SOURCES]
 for x in rows:x['XY_m']=math.hypot(x['dx'],x['dy'])
 t=next(x for x in rows if x['resource']==target);other=[x for x in rows if x['resource']!=target]
 return dict(sources=rows,target_XY_m=t['XY_m'],target_yaw_rad=abs(t['dyaw']),other_max_XY_m=max(x['XY_m'] for x in other),other_max_yaw_rad=max(abs(x['dyaw']) for x in other),RMS_XY_m=math.sqrt(sum(x['XY_m']**2 for x in rows)/7),max_XY_m=max(x['XY_m'] for x in rows),jump_over_100mm=any(x['XY_m']>JUMP for x in rows))


def classify(target_domain,m,admitted):
 if not target_domain:return '1_target_out_of_domain'
 if not m or m['target_XY_m']>XY_TOL or m['target_yaw_rad']>YAW_TOL or not admitted:return '2_not_encoded_within_budget_or_gate'
 if m['other_max_XY_m']>XY_TOL or m['other_max_yaw_rad']>YAW_TOL:return '3_encoded_with_collateral'
 return '4_encoded_correctly'


def inverse_point(region,point):
 """Inverse of the current area/vertical quantiles, no snap or iterative optimizer."""
 x,y=point;prefix=0.;examined=[]
 for i,p in enumerate(region['pieces']):
  if p['left']<=x<=p['right']:
   lo,hi=D.curved.val(p['low'],x),D.curved.val(p['high'],x)
   if hi>lo and lo<=y<hi:
    area,error=D.curved.integral(p['low'],p['high'],p['left'],x)
    u=float((prefix+area)/region['area']);v=float((y-lo)/(hi-lo))
    item=dict(piece=i,u=u,v=v,partial_area_error_m2=error)
    examined.append(item)
    if 0<=u<1 and 0<=v<1:
     output,selection=D.curved.choose(region,u,v)
     item.update(roundtrip_XY_m=math.dist(output,point),selection=selection)
     if item['roundtrip_XY_m']<=1e-8:return (u,v),examined
    if len(examined)>=32:break
  prefix+=p['area']
 raise ValueError('point_not_represented_or_numeric_boundary:'+json.dumps(examined))


def inverse_layout(raw,desired):
 output=copy.deepcopy(raw);proposals=[]
 for j,n in enumerate(D.SOURCES):
  frame=D.old.frame(n,desired)
  current=D.old.previous.prior.wrap(frame[2]+2*math.pi*raw['genes'][3*j+2]-math.pi)
  output['genes'][3*j+2]=raw['genes'][3*j+2] if current==desired[n]['yaw'] else float(((desired[n]['yaw']-frame[2]+math.pi)%(2*math.pi))/(2*math.pi))
 original=D.curved.choose
 def choose(region,u,v):
  j=len(proposals);n=D.SOURCES[j]
  # inverse_point uses original choose; avoid recursive interception.
  with patch.object(D.curved,'choose',original):
   original_point,original_selection=original(region,u,v)
   if original_point==(desired[n]['x'],desired[n]['y']):q=(u,v);attempts=[dict(method='original_genes_exact_world_match',selection=original_selection)]
   else:q,attempts=inverse_point(region,(desired[n]['x'],desired[n]['y']))
  output['genes'][3*j:3*j+2]=q
  proposals.append(dict(resource=n,genes=output['genes'][3*j:3*j+3],inverse_candidates=attempts))
  return original(region,*q)
 with patch.object(D.curved,'choose',choose):decoded=D.decode(output,'random','offline_inverse_construction')
 if decoded['category']!='constructed' or len(proposals)!=7:raise ValueError('inverse_construction_failed:'+str(decoded.get('failure')))
 return output,decoded,proposals


def cell_changes(before,after):
 result=[]
 a={x['resource']:x for x in before.get('trace',[])};b={x['resource']:x for x in after.get('trace',[])}
 for n in D.SOURCES:
  x,y=a.get(n),b.get(n)
  if not x or not y or 'selection' not in x or 'selection' not in y:result.append(dict(resource=n,missing=True));continue
  xs,ys=x['selection'],y['selection']
  result.append(dict(resource=n,piece_before=xs['piece'],piece_after=ys['piece'],component_before=xs['component'],component_after=ys['component'],polygon_cell_before=x['free_region']['pieces'][xs['piece']]['polygon_cell'],polygon_cell_after=y['free_region']['pieces'][ys['piece']]['polygon_cell'],same_free_region=fingerprint(x['free_region'])==fingerprint(y['free_region']),region_before_sha256=fingerprint(x['free_region']),region_after_sha256=fingerprint(y['free_region'])))
 return result


def verify_journals(root):
 count=0
 for p in Path(root).rglob('progress.jsonl'):
  if p.with_name('journal_pending.json').exists():raise ValueError('historical_pending_journal')
  _,_,last=saved.old.engine.Journal._prefix(None,p.read_bytes())
  if last!=read(p.with_name('status.json'))['last_progress']:raise ValueError('historical_journal_integrity')
  count+=1
 return count


def prepare(root):
 root=Path(root)
 if root.exists():raise ValueError('fresh_offline_root_required')
 roots={n:ROOT/'results/case2'/n for n in ('s5','s5c1','sv2')}
 # Full historical verifiers are strictly read-only.
 saved.verify(roots['sv2']);saved.old.verify(roots['s5'])
 journals={n:verify_journals(p) for n,p in roots.items()}
 inventory={n:saved.frozen.inventory(p) for n,p in roots.items()}
 anchors=[]
 for method in ('ga','base','rcp'):
  source=roots['s5' if method=='ga' else 'sv2'];rows=saved.old.legacy.rows(source,method)
  eligible=[r for r in rows if r.get('complete') and r.get('continuous_replay_PASS') and r.get('J') is not None]
  best=min(eligible,key=lambda r:(r['J'],r['slot_id']))
  proof=saved.saved_proof(source,method,best)
  if not proof['complete_replay_PASS']:raise ValueError('best_not_verified_complete')
  path=saved.old.legacy.slot_dir(source,method,best['generation'],best['index'])
  record=read(path/'proposal.json');decoded=unwrap(path/'constructive_decode.json')
  if decoded['raw']!=best['genotype'] or decoded['candidate_sha256']!=best['candidate_sha256']:raise ValueError('best_binding')
  anchors.append(dict(method=method,slot=best['slot_id'],source=str(path),summary_sha256=sha(path/'summary.json'),candidate_sha256=best['candidate_sha256'],genotype=best['genotype'],candidate=record['candidate'],M=best['M'],A=best['A'],J=best['J'],proof=proof,decoded=decoded))
 targets=[]
 for a in anchors:
  for n in D.SOURCES:
   shifts=[(axis,sgn*mm/1000.) for mm in (10,25,50) for axis in ('x','y') for sgn in (-1,1)]+[('yaw',v) for v in (-.025,-.010,.010,.025)]
   for axis,delta in shifts:
    layout=copy.deepcopy(a['candidate']['layout']);layout[n][axis]+=delta
    if axis=='yaw':layout[n][axis]=(layout[n][axis]+math.pi)%(2*math.pi)-math.pi
    targets.append(dict(id=f"{a['method']}_{n}_{axis}_{delta:+.6f}",method=a['method'],resource=n,axis=axis,delta=delta,desired=layout,desired_sha256=fingerprint(layout)))
 root.mkdir(parents=True)
 put(root/'historical_inventory.json',inventory);put(root/'anchors.json',anchors)
 contract=dict(version=VERSION,targets=targets,target_count=len(targets),seed='none: fixed Cartesian enumeration',tolerances=dict(XY_m=XY_TOL,yaw_rad=YAW_TOL),yaw_delta_rad=[-.025,-.010,.010,.025],placement_order=list(D.FIXED+D.SOURCES),fixed='bases, fixture, order per own anchor',procedures=['single_source_triplet','sequential_inverse_all_sources_preserving_world_targets'],max_forward_decoder_calls_per_target=3,max_inverse_representations_per_source=32,max_total_decoder_calls=3*len(targets)+3,inversion=D.curved.CAPS,geometry_caps=D.old.geo.CAPS,classification='not found within finite algorithm is not proof of global non-encodability',jump_diagnostic_threshold_m=JUMP,no_API_IK_PyBullet=True,inventory_sha256=sha(root/'historical_inventory.json'),anchors_sha256=sha(root/'anchors.json'),historical_journals=journals,code_sha256={str(p.relative_to(ROOT)):sha(p) for p in [Path(__file__),Path(D.__file__),Path(D.curved.__file__),Path(D.old.geo.__file__)]})
 put(root/'preregistration.json',contract);print(json.dumps(dict(event='preregistered',targets=len(targets),anchors=[(a['method'],a['slot'],a['J']) for a in anchors])),flush=True)
 return contract


def attempt(root,t,a):
 tick=time.perf_counter();raw=a['genotype'];desired=t['desired'];candidate=copy.deepcopy(a['candidate']);candidate['layout']=desired
 domain=D.old.pilot.preflight(candidate,D.old.inputs()[0]);preflight=D.old.reach.check(candidate) if domain['in_domain'] else None
 r=dict(**t,anchor_slot=a['slot'],anchor_candidate_sha256=a['candidate_sha256'],target_domain=domain,target_preflight=preflight,original_genotype=raw,desired_pose=desired[t['resource']],desired_order_id=raw['order_id'],inverse=None,compensated=None,direct=None,failure=None,decoder_calls=0)
 baseline=a['candidate']['layout']
 if not domain['in_domain']:
  r['classification']='1_target_out_of_domain';r['failure']=domain['failure_details'];r['wall_s']=time.perf_counter()-tick;return r
 try:
  r['decoder_calls']+=1;genes,inv,derivation=inverse_layout(raw,desired)
  r['inverse']=dict(genotype=genes,genotype_sha256=fingerprint(genes),derivation=derivation,trace_cells=cell_changes(a['decoded'],inv))
 except (ValueError,D.old.geo.NumericalUnresolved,ArithmeticError) as e:
  r.update(classification='2_not_encoded_within_budget_or_gate',failure=dict(type=type(e).__name__,reason=str(e)),wall_s=time.perf_counter()-tick);return r
 for kind,g in [('compensated',genes),('direct',dict(raw,genes=list(raw['genes'])))]:
  if kind=='direct':
   j=D.SOURCES.index(t['resource']);g['genes'][3*j:3*j+3]=genes['genes'][3*j:3*j+3]
  r['decoder_calls']+=1;d=D.decode(g,'random',t['id']+'_'+kind)
  actual=d.get('candidate',{});obtained=actual['layout'] if actual else d.get('layout')
  m=metric(obtained,desired,t['resource']);movement=metric(obtained,baseline,t['resource'])
  result=dict(genotype=g,genotype_sha256=fingerprint(g),candidate_sha256=d.get('candidate_sha256'),obtained=obtained,desired_error=m,from_anchor=movement,category=d['category'],failure=d.get('failure'),domain=d.get('domain'),preflight=d.get('preflight'),admitted=d.get('admitted',False),cells=cell_changes(a['decoded'],d),decoder_wall_s=d['wall_s'])
  result['classification']=classify(True,m,result['admitted'])
  if any(obtained.get(n)!=baseline[n] for n in D.FIXED) or g['order_id']!=raw['order_id']:raise ValueError('fixed_state_or_order_changed')
  r[kind]=result
 r['classification']=r['compensated']['classification'];r['wall_s']=time.perf_counter()-tick;return r


def summarize(root,rows,contract):
 flat=[];piece_rows=[];seen={}
 for r in rows:
  item={k:r[k] for k in ('id','method','resource','axis','delta','classification','decoder_calls','wall_s')}
  item.update(desired_sha256=r['desired_sha256'],target_domain=r['target_domain']['in_domain'],target_preflight=r['target_preflight']['decision'] if r['target_preflight'] else None,failure=json.dumps(r['failure']),original_genes=json.dumps(r['original_genotype']['genes']),desired_poses=json.dumps(r['desired']))
  for kind in ('direct','compensated'):
   o=r[kind];item[kind+'_classification']=o['classification'] if o else None
   item[kind+'_genes']=json.dumps(o['genotype']['genes']) if o else None
   item[kind+'_poses']=json.dumps(o['obtained']) if o else None
   item[kind+'_candidate_sha256']=o['candidate_sha256'] if o else None
   item[kind+'_failure']=json.dumps(o['failure']) if o else None
   item[kind+'_admitted']=o['admitted'] if o else None
   item[kind+'_domain']=o['domain']['in_domain'] if o and o['domain'] else None
   item[kind+'_preflight']=o['preflight']['decision'] if o and o['preflight'] else None
   if o:
    deltas=[((x-y+.5)%1-.5) if i%3==2 else x-y for i,(x,y) in enumerate(zip(o['genotype']['genes'],r['original_genotype']['genes']))]
    item[kind+'_gene_RMS']=math.sqrt(sum(v*v for v in deltas)/21);item[kind+'_gene_max']=max(abs(v) for v in deltas)
    item[kind+'_gene_changed_count']=sum(v!=0 for v in deltas)
   for key in ('target_XY_m','target_yaw_rad','other_max_XY_m','other_max_yaw_rad','RMS_XY_m','max_XY_m','jump_over_100mm'):
    item[kind+'_'+key]=o['desired_error'][key] if o and o['desired_error'] else None
   if o:
    h=o['candidate_sha256'];item[kind+'_duplicate_of']=seen.get((kind,h)) if h else None
    if h:seen.setdefault((kind,h),r['id'])
    for c in o['cells']:piece_rows.append(dict(id=r['id'],procedure=kind,**c))
  flat.append(item)
 def csvout(path,values):
  keys=list(dict.fromkeys(k for r in values for k in r))
  with path.open('w',newline='',encoding='utf-8-sig') as f:
   w=csv.DictWriter(f,keys);w.writeheader();w.writerows(values)
 csvout(root/'targets.csv',flat);csvout(root/'cells.csv',piece_rows)
 summary=[]
 for method in ('ga','base','rcp'):
  rr=[r for r in rows if r['method']==method]
  s=dict(method=method,targets=len(rr),target_out_of_domain=sum(not x['target_domain']['in_domain'] for x in rr),wall_s=sum(x['wall_s'] for x in rr),decoder_calls=sum(x['decoder_calls'] for x in rr))
  for kind in ('direct','compensated'):
   s[kind+'_correct']=sum(x[kind] is not None and x[kind]['classification']=='4_encoded_correctly' for x in rr)
   s[kind+'_target_within_tolerance']=sum(x[kind] is not None and x[kind]['desired_error'] is not None and x[kind]['desired_error']['target_XY_m']<=XY_TOL and x[kind]['desired_error']['target_yaw_rad']<=YAW_TOL for x in rr)
   s[kind+'_collateral_jump_100mm']=sum(x[kind] is not None and x[kind]['desired_error'] is not None and x[kind]['desired_error']['other_max_XY_m']>JUMP for x in rr)
   s[kind+'_categories']={c:sum((x[kind]['classification'] if x[kind] else x['classification'])==c for x in rr) for c in ('1_target_out_of_domain','2_not_encoded_within_budget_or_gate','3_encoded_with_collateral','4_encoded_correctly')}
  summary.append(s)
 put(root/'summary.json',dict(version=VERSION,results=summary,total_wall_s=sum(r['wall_s'] for r in rows),all_targets=len(rows),no_physics=True))
 lines=['# Decoder: controllabilita locale world (offline)','',f"Coorte preregistrata: {len(rows)} target, tre best completi verificati. Nessuna API, IK o scena fisica.",'','| Metodo | Target | Fuori dominio | Solo tripletto: corretti | Inversione sequenziale: corretti | Salti collaterali >100 mm: tripletto / sequenziale |','|---|---:|---:|---:|---:|---:|']
 for s in summary:lines.append(f"| {s['method']} | {s['targets']} | {s['target_out_of_domain']} | {s['direct_correct']} | {s['compensated_correct']} | {s['direct_collateral_jump_100mm']} / {s['compensated_collateral_jump_100mm']} |")
 lines+=['','Tolleranze di osservazione: 1 mm e 0.001 rad; nessuna tolleranza geometrica modificata. Il target varia una sola source; tutte le altre pose sono desiderate invariate.','Inversione sequenziale ricava area-cumulata e quantile verticale per ciascuna source in ordine di collocamento; puo cambiare geni delle source successive per conservarne le pose world. Una decodifica finale SENZA intercettazioni verifica i geni trovati con il decoder esistente.','La prova solo-tripletto mantiene tutti gli altri geni originari: evidenzia effetti collaterali del mapping. Nessuna correzione interna al decoder.','Categoria 2 significa procedura finita non riuscita o gate originale non superato: non prova non codificabilita globale. Celle/componenti sono indici locali a regioni diverse, non identita persistenti.','Gli esiti sono geometrici/algebrici, non fattibilita di un ciclo. Nessun M/J per queste perturbazioni.','CSV: targets.csv (geni, pose target/ottenute, errori, hash, gate); cells.csv (tutte le source). JSON per target include certificati e derivazione.']
 (root/'report.md').write_text('\n'.join(lines)+'\n',encoding='utf-8')
 return summary


def run(root):
 root=Path(root);contract=read(root/'preregistration.json');anchors={x['method']:x for x in read(root/'anchors.json')}
 if sha(root/'anchors.json')!=contract['anchors_sha256']:raise ValueError('anchor_changed')
 for p,h in contract['code_sha256'].items():
  if sha(ROOT/p)!=h:raise ValueError('offline_code_changed')
 baselines={}
 for method,a in anchors.items():
  b=D.decode(a['genotype'],method,'offline_anchor_roundtrip')
  if b['candidate_sha256']!=a['candidate_sha256'] or not b['admitted']:raise ValueError('anchor_decoder_roundtrip_changed')
  baselines[method]=dict(candidate_sha256=b['candidate_sha256'],wall_s=b['wall_s'],admitted=b['admitted'])
 put(root/'baseline_roundtrips.json',baselines)
 rows=[]
 for t in contract['targets']:
  path=root/'targets'/(t['id']+'.json')
  if path.exists():r=read(path)
  else:
   r=attempt(root,t,anchors[t['method']]);put(path,r)
  rows.append(r)
  print(json.dumps(dict(done=len(rows),total=len(contract['targets']),id=r['id'],classification=r['classification'],wall_s=r['wall_s'])),flush=True)
 if sum(r['decoder_calls'] for r in rows)>contract['max_total_decoder_calls']:raise ValueError('offline_budget_exceeded')
 actual={n:saved.frozen.inventory(ROOT/'results/case2'/n) for n in ('s5','s5c1','sv2')}
 if actual!=read(root/'historical_inventory.json'):raise ValueError('historical_results_changed')
 summary=summarize(root,rows,contract)
 put(root/'qualification.json',dict(integrity='PASS',historical_inventory_unchanged=True,journals=contract['historical_journals'],decoder_calls=sum(r['decoder_calls'] for r in rows)+3,API=0,IK=0,physical_scenes=0,result_sha256={str(p.relative_to(root)):sha(p) for p in root.rglob('*') if p.is_file()}))
 print(json.dumps(summary,indent=2))


def main():
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('mode',choices=('prepare','run'));p.add_argument('--root',type=Path,default=DEFAULT);a=p.parse_args();guard()
 with saved.frozen.integrity_cache():
  if a.mode=='prepare':prepare(a.root)
  else:run(a.root)
if __name__=='__main__':main()
