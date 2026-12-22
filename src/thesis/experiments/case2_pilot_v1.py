"""Exploratory serial Case2 pilot: pure sampler, augmented DAG and objective."""
import copy,hashlib,itertools,json,math,random
from pathlib import Path
from thesis.benchmarks.case2_candidate import RESOURCES,TASKS,PlanarPose
from thesis.benchmarks.case2_cycle_candidate import fingerprint
from thesis.benchmarks.case2_domain import load_case2_domain_definition,validate_case2_candidate,_world_corners
ROOT=Path(__file__).resolve().parents[3]
NOMINAL=ROOT/'src/thesis/configs/case2_cycle_nominal_candidate_v2.json'
M0=88.982300522
A0=1.286034758
PARKS={'park_Fanuc_after_P5':('Fanuc',{'P1','P2','P5'}),
       'park_UR5e_after_P6':('UR5e',{'P3','P6'}),
       'park_Fanuc_after_P7':('Fanuc',{'P7'})}

def nominal():return json.loads(NOMINAL.read_bytes())
def precedence(definition=None):
 definition=definition or load_case2_domain_definition()
 edges={task:set(parents)-{'P0'} for task,parents in definition.predecessors}
 edges.update({name:set(parents) for name,(_,parents) in PARKS.items()})
 edges['P6'].add('park_Fanuc_after_P5');edges['P7'].add('park_UR5e_after_P6')
 return edges

def orders(definition=None):
 edges=precedence(definition);answer=[]
 def walk(prefix):
  if len(prefix)==len(edges):answer.append(tuple(prefix));return
  for name in sorted(set(edges)-set(prefix)):
   if edges[name]<=set(prefix):walk(prefix+[name])
 walk([])
 if not answer:raise ValueError('pilot_DAG_cycle')
 return tuple(answer)

def actions(order,definition=None):
 edges=precedence(definition);done=set();rows=[];previous=None
 if len(order)!=len(edges) or set(order)!=set(edges):raise ValueError('pilot_action_set')
 for name in order:
  if not edges[name]<=done:raise ValueError('pilot_precedence:'+name)
  deps=edges[name]|({previous} if previous else set())
  row={'id':name,'after':sorted(deps)}
  row.update({'kind':'task','task':name} if name in TASKS else {'kind':'parking','robot':PARKS[name][0],'target':'HOME'})
  rows.append(row);done.add(name);previous=name
 return rows

def inventory_trace(candidate,definition=None):
 n=nominal()
 if candidate.get('schema')!=n['schema']:raise ValueError('pilot_candidate_schema')
 if candidate['allocation']!=n['allocation']:raise ValueError('pilot_fixed_allocation')
 rows=candidate['schedule']['actions'];order=[r['id'] for r in rows]
 if candidate['schedule']['mode']!='sequential_actions_v2' or rows!=actions(order,definition):raise ValueError('pilot_serial_parking_contract')
 installed={'P0'};trace=[];parked=set()
 deps=dict((definition or load_case2_domain_definition()).predecessors)
 for row in rows:
  before=sorted(installed)
  if row['kind']=='task':
   task=row['task'];robot=n['allocation'][task]['robot']
   if not set(deps[task])<=installed:raise ValueError('pilot_inventory_predecessor')
   installed.add(task);parked.discard(robot)
  else:parked.add(row['robot'])
  trace.append({'action':row['id'],'installed_before':before,'inventory':{p:'installed_goal' if p in installed else 'source' for p in ('P0',*TASKS)},'parked':sorted(parked)})
 if parked!={'UR5e','Fanuc'}:raise ValueError('pilot_final_parking')
 return trace

def area(layout,definition=None):
 definition=definition or load_case2_domain_definition()
 vertices=[p for name,boxes in definition.footprints for box in boxes for p in _world_corners(PlanarPose(**layout[name]),box)]
 bounds={a:[min(p[i] for p in vertices),max(p[i] for p in vertices)] for i,a in enumerate(('x','y'))}
 return {'area_m2':(bounds['x'][1]-bounds['x'][0])*(bounds['y'][1]-bounds['y'][0]),'bounds':bounds}

def preflight(candidate,definition=None):
 definition=definition or load_case2_domain_definition();inventory_trace(candidate,definition)
 projected={'schema':'case2_candidate_v1','layout':candidate['layout'],'allocation':candidate['allocation'],
  'schedule':{'mode':'synchronized_batches_v1','waiting_state':'HOME_open_empty','batches':[[a['task']] for a in candidate['schedule']['actions'] if a['kind']=='task']}}
 return validate_case2_candidate(projected,definition)

def sample(seed,index,definition=None):
 if type(seed) is not int or type(index) is not int or index<0:raise ValueError('pilot_seed_index')
 definition=definition or load_case2_domain_definition()
 stream=int(hashlib.sha256(f'case2_pilot_v1:{seed}:{index}'.encode()).hexdigest(),16)
 rng=random.Random(stream);candidate=nominal();x0,x1,y0,y1=definition.table_bounds
 for name in RESOURCES:candidate['layout'][name]={'x':rng.uniform(x0,x1),'y':rng.uniform(y0,y1),'yaw':rng.random()*2*math.pi-math.pi}
 choices=orders(definition);candidate['schedule']['actions']=actions(choices[rng.randrange(len(choices))],definition)
 return candidate

def objective(result,area_m2):
 if result.get('evaluation_status')!='pass' or not result.get('simulation_complete') or not result.get('validation_complete'):return None
 if result.get('inventory')!={p:'installed_goal' for p in ('P0',*TASKS)}:raise ValueError('pilot_incomplete_inventory_on_pass')
 rows=result.get('actions',[])
 if len(rows)!=10 or set(r['id'] for r in rows)!=set(precedence()) or any(r['status']!='pass' for r in rows) or rows[-1]['id']!='park_Fanuc_after_P7':raise ValueError('pilot_incomplete_actions_on_pass')
 if result.get('checkpoint',{}).get('next_action_index')!=10:raise ValueError('pilot_incomplete_checkpoint_on_pass')
 robots=result.get('state',{}).get('robots',{})
 if set(robots)!={'UR5e','Fanuc'} or any(a['holding'] is not None or a['tool_closed'] for a in robots.values()):raise ValueError('pilot_nonempty_final_robot')
 m=result.get('makespan_s')
 if type(m) not in (int,float) or not math.isfinite(m) or m<0 or not math.isfinite(area_m2) or area_m2<=0:raise ValueError('pilot_invalid_objective_metric')
 return .5*m/M0+.5*area_m2/A0

def outcome(result):
 status=result.get('evaluation_status')
 if status=='pass' and result.get('simulation_complete') and result.get('validation_complete'):return 'feasible'
 if status=='out_of_domain':return 'out_of_domain'
 if status=="reachability_rejected":return "reachability_rejected"
 if result.get('error'):return 'infrastructure_error'
 if status=='collision' and result.get('first_failure'):return 'measured_collision'
 if status=='contact_geometry_mismatch':return 'unqualified_contact'
 if status in ('timeout','path_search_exhausted','incomplete','execution_interrupted','collision'):return 'timeout/incomplete'
 return 'other_failure'
