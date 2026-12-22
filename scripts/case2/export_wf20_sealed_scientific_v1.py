"""Light read-only export of sealed WF20 results; no simulator/controller imports.

Reads only manifest, summary seals, main journal, invocation and maintenance
receipts. It does not verify physical packs or certify whole-campaign integrity.
Run only after writers stop. Output must be a fresh directory outside the root.
"""
import argparse,csv,hashlib,json,math
from pathlib import Path
from xml.sax.saxutils import escape
METHODS=('base','random','ga','rcp')
VERSION='WF20_sealed_scientific_export_v1'
def encode(value):return json.dumps(value,sort_keys=True,separators=(',',':'),allow_nan=False).encode()
def digest(raw):return hashlib.sha256(raw).hexdigest()

def collect(root):
    root=Path(root).resolve();inputs={}
    def read(path,sealed=True):
        raw=path.read_bytes();inputs[path]=digest(raw);value=json.loads(raw)
        if sealed:
            if digest(encode(value['payload']))!=value['sha256']:raise ValueError('invalid_seal:'+str(path))
            value=value['payload']
        return value
    manifest=read(root/'manifest.json');revisions={}
    for name in ('p4/manifest.json','ncr1/manifest.json'):
        if (root/name).exists():revisions[name]=read(root/name)
    if manifest['planned']!=320:raise ValueError('not_WF20')
    if (root/'journal/journal_pending.json').exists():raise ValueError('pending_journal')
    path=root/'journal/progress.jsonl';raw=path.read_bytes();inputs[path]=digest(raw)
    if not raw.endswith(b'\n'):raise ValueError('truncated_journal')
    previous='0'*64;seals={};last=None
    for i,line in enumerate(raw.splitlines(),1):
        event=json.loads(line);claimed=event['journal_sha256']
        if event['journal_sequence']!=i or event['journal_previous_sha256']!=previous or digest(encode({k:v for k,v in event.items() if k!='journal_sha256'}))!=claimed:
            raise ValueError('journal_chain')
        previous=claimed;last=event
        if event['kind']=='slot_sealed':
            key=(event['method'],event['generation'],event['index'])
            if key in seals:raise ValueError('duplicate_slot_seal')
            seals[key]=event['summary_sha256']
    if read(root/'journal/status.json',False)['last_progress']!=last:raise ValueError('journal_status')
    paths=sorted(root.glob('*/generation_*/slot_*/summary.json'));rows=[];curves=[];totals=[]
    for method in METHODS:
        own=[];best=None;known=complete=unknown=0;first=None
        for path in paths:
            if path.relative_to(root).parts[0]!=method:continue
            row=read(path);g=row['generation'];i=row['index'];key=(method,g,i)
            if row['method']!=method or not (0<=g<20 and 0<=i<4) or path!=root/method/f'generation_{g:03d}'/f'slot_{i:03d}'/'summary.json':raise ValueError('slot_identity')
            if inputs[path]!=seals.get(key):raise ValueError('summary_journal_binding')
            if 4*g+i!=len(own):raise ValueError('noncontiguous_method_prefix')
            censored=bool(row.get('censored_infrastructure') or row['category']=='infrastructure_error')
            if censored and (row['complete'] or any(row.get(k) is not None for k in ('M','A','J'))):raise ValueError('invented_censored_result')
            if row['complete']:
                if not all(type(row.get(k)) in (int,float) and math.isfinite(row[k]) for k in ('M','A','J')):raise ValueError('invalid_complete_metrics')
                complete+=1;first=first or len(own)+1
                if best is None or row['J']<best['J']:best=row
            elif any(row.get(k) is not None for k in ('M','A','J')):raise ValueError('incomplete_fitness')
            unknown+=int(censored);known+=int(not censored)
            n=len(own)+1
            physical_manifest=path.parent/'evaluation/manifest.json'
            planning_seed=read(physical_manifest,False).get('planning_seed') if physical_manifest.exists() else manifest.get('planning_seed')
            if planning_seed is None and censored and row.get('candidate_sha256') is not None and revisions.get('ncr1/manifest.json',{}).get('candidate_sha256')==row.get('candidate_sha256'):
                planning_seed=revisions['ncr1/manifest.json'].get('planning_seed')
            own.append(row)
            rows.append(dict(method=method,generation=g,iteration=g+1,slot=i,proposal=n,
                generation_seed=manifest['generation_seeds'][g],planning_seed=planning_seed,
                category=row['category'],complete=row['complete'],infrastructure_unknown=censored,
                reason=row.get('reason'),evaluation_status=row.get('evaluation_status'),record_kind=row.get('record_kind'),
                physics_executed=row.get('physics_executed'),physical_attempts=row.get('physical_attempts'),
                J=row.get('J'),M=row.get('M'),A=row.get('A'),candidate_sha256=row.get('candidate_sha256'),
                native_wall_s=None if row.get('native_wall_s_unavailable') else row.get('native_wall_s'),
                slot_controller_wall_s=row.get('controller_wall_s'),genotype=row.get('genotype'),layout=row.get('selector'),
                execution_revision=row.get('execution_revision'),collision_check_revision=row.get('collision_check_revision'),
                summary_sha256=inputs[path]))
            curves.append(dict(method=method,generation=g,proposal=n,complete=complete,known_outcomes=known,
                unknown_outcomes=unknown,feasible_fraction_known=complete/known if known else None,
                feasible_fraction_lower=complete/n,feasible_fraction_upper=(complete+unknown)/n,
                best_J=best['J'] if best else None,best_M=best['M'] if best else None,best_A=best['A'] if best else None,
                first_feasible_proposal=first))
        totals.append(dict(method=method,sealed=len(own),complete=complete,known_outcomes=known,unknown_outcomes=unknown,
            best_J=best['J'] if best else None,best_M=best['M'] if best else None,best_A=best['A'] if best else None,
            feasible_fraction_known=complete/known if known else None,
            feasible_fraction_lower=complete/len(own) if own else None,
            feasible_fraction_upper=(complete+unknown)/len(own) if own else None,first_feasible_proposal=first))
    if len(rows)!=len(seals):raise ValueError('missing_sealed_summary')
    api_starts=sorted(root.glob('*/generation_*/api_sessions/session_*/start.json'))
    if any(not p.with_name('finish.json').exists() or p.with_name('journal_pending.json').exists() for p in api_starts):raise ValueError('uncertain_API_session')
    invocations=[]
    for start in sorted(root.glob('invocations/*/start.json')):
        finish=start.with_name('finish.json')
        if not finish.exists():raise ValueError('unknown_invocation:'+start.parent.name)
        a=read(start);b=read(finish)
        invocations.append(dict(invocation=start.parent.name,method=a['method'],wall_s=b['wall_s'],start=a,finish=b))
    for marker in root.glob('*/generation_*/slot_*/evaluation_started.json'):
        if not marker.with_name('summary.json').exists():raise ValueError('unsealed_evaluation')
    for total in totals:
        own=[r for r in rows if r['method']==total['method']]
        total['invocation_accounted_wall_s']=sum(r['wall_s'] for r in invocations if r['method']==total['method'])
        total['native_recorded_wall_s']=sum(r['native_wall_s'] for r in own if r['native_wall_s'] is not None)
        total['native_unknown_slots']=sum(bool(r['physics_executed']) and r['native_wall_s'] is None for r in own)
    monitors=[]
    for path in sorted((root/'storage_monitor').glob('*')):
        if path.is_file():
            value=read(path);monitors.append(dict(receipt=path.name,method=value['method'],
                maintenance_wall_s=value['maintenance_wall_s'],wrapper_wall_s=value['wrapper_wall_s']))
    # No stat-based trust: re-read every small export input before publication.
    for path,expected in inputs.items():
        if digest(path.read_bytes())!=expected:raise ValueError('export_input_changed')
    if paths!=sorted(root.glob('*/generation_*/slot_*/summary.json')) or (root/'journal/journal_pending.json').exists():raise ValueError('export_namespace_changed')
    if api_starts!=sorted(root.glob('*/generation_*/api_sessions/session_*/start.json')):raise ValueError('API_namespace_changed')
    if len(invocations)!=len(list(root.glob('invocations/*/start.json'))):raise ValueError('invocation_namespace_changed')
    return dict(manifest=manifest,slots=rows,convergence=curves,methods=totals,invocations=invocations,maintenance=monitors,
        provenance=dict(version=VERSION,root=str(root),full_campaign_verification=False,planned=320,sealed=len(rows),complete_proposal_budget=len(rows)==320,
            source_files_sha256={p.relative_to(root).as_posix():h for p,h in inputs.items()},recovery_revisions=revisions,
            invocation_accounted_wall_s=sum(r['wall_s'] for r in invocations),
            cost_note='Do not sum slot, native, invocation, wrapper and maintenance spans: they overlap. Lost-attempt invocation charges may be upper bounds, not measured native time. Global invocation accounting excludes some external audits.'))

def csvwrite(path,rows):
    fields=list(rows[0]) if rows else ['no_records']
    with path.open('w',newline='',encoding='utf-8') as stream:
        writer=csv.DictWriter(stream,fieldnames=fields);writer.writeheader()
        writer.writerows({k:json.dumps(v,sort_keys=True) if isinstance(v,(dict,list)) else v for k,v in row.items()} for row in rows)

def svg(curves,key,title):
    colors=dict(base='#0072b2',random='#009e73',ga='#d55e00',rcp='#cc79a7')
    points=[r[key] for r in curves if r[key] is not None]
    low=min(points) if points else 0;high=max(points) if points else 1
    if high==low:low-=.05;high+=.05
    width=720;height=400;left=70;right=560;top=35;bottom=345
    result=[f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" viewBox="0 0 {width} {height}">',
        '<rect width="100%" height="100%" fill="white"/>',f'<text x="70" y="20">{escape(title)}</text>',
        f'<path d="M {left} {top} V {bottom} H {right}" stroke="black" fill="none"/>',
        '<text x="260" y="390">Logical proposals per method</text>']
    for n in range(5):
        x=left+(right-left)*n/4;v=80*n/4
        result.append(f'<text x="{x}" y="365" font-size="12">{v:g}</text>')
        value=low+(high-low)*n/4;y=bottom-(bottom-top)*n/4
        result.append(f'<text x="3" y="{y}" font-size="11">{value:.4g}</text>')
    for index,method in enumerate(METHODS):
        own=[r for r in curves if r['method']==method and r[key] is not None];coords=[]
        for row in own:
            x=left+(right-left)*row['proposal']/80;y=bottom-(row[key]-low)/(high-low)*(bottom-top)
            if coords:coords.append((x,coords[-1][1]))
            coords.append((x,y))
        if coords:result.append(f'<polyline points="'+ ' '.join(f'{x:.2f},{y:.2f}' for x,y in coords)+f'" stroke="{colors[method]}" fill="none"/>')
        result.append(f'<text x="580" y="{60+index*25}" fill="{colors[method]}">{method}</text>')
    return '\n'.join(result+['</svg>'])

def export(root,output,*,stopped=False):
    root=Path(root).resolve();output=Path(output).resolve()
    if not stopped:raise ValueError('explicit_stopped_source_acknowledgement_required')
    if output==root or root in output.parents or output in root.parents:raise ValueError('output_must_be_separate')
    if output.exists():raise ValueError('fresh_output_required')
    value=collect(root);output.mkdir(parents=True,exist_ok=False)
    for key in ('slots','convergence','methods','invocations','maintenance'):csvwrite(output/(key+'.csv'),value[key])
    for key in ('slots','provenance','manifest'):(output/(key+'.json')).write_text(json.dumps(value[key],indent=2,allow_nan=False),encoding='utf-8')
    (output/'convergence_J.svg').write_text(svg(value['convergence'],'best_J','Best observed feasible J'),encoding='utf-8')
    (output/'feasible_fraction.svg').write_text(svg(value['convergence'],'feasible_fraction_known','Observed complete fraction among known outcomes'),encoding='utf-8')
    (output/'README.txt').write_text('J, M (simulated makespan) and A (objective footprint) are copied from sealed summaries; no fitness is imputed. CSV curves use per-method logical proposal prefixes, including censored slots. Before the first complete outcome, best J is missing. Known-outcome fractions exclude infrastructure-unknown outcomes; lower/upper bounds include them. Different prefix lengths are not equal evaluation budgets. Native, slot, invocation, maintenance and wrapper costs overlap and must not be added. Invocation charges can be conservative lost-attempt upper bounds. This export checks its input seals/main journal, not the complete physical packs or campaign. Source must remain stopped throughout export. Recovery and code identities are preserved in manifest.json and provenance.json.',encoding='utf-8')
    return dict(output=str(output),sealed=len(value['slots']),full_campaign_verification=False)

if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--root',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True);parser.add_argument('--acknowledge-stopped-source',action='store_true')
    args=parser.parse_args();print(json.dumps(export(args.root,args.output,stopped=args.acknowledge_stopped_source)))




