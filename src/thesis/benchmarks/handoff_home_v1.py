"""Opt-in serial handoff HOME contract; no changes to historical evaluators."""
import copy
from dataclasses import dataclass
from thesis.benchmarks.case2_cycle_v2 import CycleStop
VERSION='case2_handoff_home_v1'

@dataclass(frozen=True)
class HandoffHomePolicy:
    version: str=VERSION
    def __post_init__(self):
        if self.version!=VERSION:raise ValueError('unsupported_handoff_policy')
    def descriptor(self):
        return {'version':self.version,'trigger':'assigned robot changes between consecutive tasks',
            'target':'previous task robot HOME, empty and tool off; actual joints, no reset',
            'explicit_parking':'retain originals; a successful intervening parking covers the handoff',
            'already_HOME':'no search or motion; fresh simultaneous checks, zero simulated duration',
            'budgets':'shared native candidate ledger, existing task/edge limits; no extra allowance',
            'methods':'identical for Random, GA, VLM Base and VLM+RCP'}
    def compile(self,candidate):
        out=copy.deepcopy(candidate);rows=[];decisions=[];inserted=set();previous_robot=None;previous_task=None;parked={}
        reserved={a['id'] for a in candidate['schedule']['actions']}
        for source in candidate['schedule']['actions']:
            action=copy.deepcopy(source)
            if action['kind']=='task':
                robot=candidate['allocation'][action['task']]['robot']
                if previous_robot is not None and robot!=previous_robot:
                    decision={'previous_task':previous_task,'next_task':action['task'],'from_robot':previous_robot,'to_robot':robot,
                        'covered_by_explicit_parking':parked.get(previous_robot),'inserted_action':None}
                    if previous_robot not in parked:
                        name='handoff_HOME_'+previous_robot+'_before_'+action['id']
                        if name in reserved:raise ValueError('reserved_handoff_action_id_collision:'+name)
                        reserved.add(name);inserted.add(name)
                        rows.append({'id':name,'kind':'parking','robot':previous_robot,'target':'HOME','after':[rows[-1]['id']]})
                        action['after'].append(name);decision['inserted_action']=name
                    decisions.append(decision)
                parked.pop(robot,None);previous_robot=robot;previous_task=action['task']
            else:parked[action['robot']]=action['id']
            rows.append(action)
        out['schedule']['actions']=rows
        return out,decisions,inserted


def check_empty_home(engine,robot):
    arm=engine.state['robots'][robot]
    if arm['holding'] is not None or arm['tool_closed']:raise CycleStop('handoff_requires_empty_tool_off','incomplete')
    if arm['joints_rad']!=engine.backend.homes[robot]:raise CycleStop('handoff_HOME_not_reached','incomplete')


def execute_parking(engine,action,*,handoff=False):
    robot=action['robot'];before=copy.deepcopy(engine.state);arm=before['robots'][robot]
    if arm['holding'] is not None or arm['tool_closed']:raise CycleStop('parking_requires_empty_tool_off','incomplete')
    if handoff and arm['joints_rad']==engine.backend.homes[robot]:
        for label in ('UR5e','Fanuc'):engine.sample(engine.state,label,None,'handoff_already_HOME')
        mode='already_HOME_checked_no_motion'
    else:
        engine.connect(robot,None,action['id'],engine.backend.homes[robot]);mode='planned_and_replayed'
    check_empty_home(engine,robot);after=engine.state;passive='Fanuc' if robot=='UR5e' else 'UR5e'
    if (after['robots'][passive]!=before['robots'][passive] or after['parts']!=before['parts']
        or after['inventory']!=before['inventory'] or after['time_s']<before['time_s']):
        raise CycleStop('handoff_changed_unrelated_state','incomplete')
    return mode
