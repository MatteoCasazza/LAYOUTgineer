"""Scoped, deterministic P6 endpoint diagnostic; production inputs stay unchanged."""
from pathlib import Path
import sys, json, math, inspect, hashlib, subprocess, importlib.metadata
import xml.etree.ElementTree as ET
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
from scipy.stats import qmc
ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT/'src'))
import pybullet as p
import thesis.benchmarks.case2_endpoint_ik as audit
import thesis.kinematics.ur5e_analytic_ik as analytic
from thesis.benchmarks.case2_static_pybullet import direct_connection, load_case2_static_scene
from thesis.benchmarks.case2_fanuc_proxy_pybullet import temporary_derivative, digest
from thesis.benchmarks.case2_grasp_interfaces import link_transform


def skew(v):
    x,y,z=v
    return np.array([[0,-z,y],[z,0,-x],[-y,x,0.]])


def urdf_chain(path):
    root=ET.parse(path).getroot()
    joints={j.find('child').get('link'):j for j in root.findall('joint')}
    chain=[]; child='robotiq_hande_end'
    while child != 'base_link' and child in joints:
        j=joints[child]; origin=j.find('origin')
        xyz=np.fromstring(origin.get('xyz','0 0 0'),sep=' ')
        rpy=np.fromstring(origin.get('rpy','0 0 0'),sep=' ')
        t=np.eye(4); t[:3,3]=xyz; t[:3,:3]=Rotation.from_euler('xyz',rpy).as_matrix()
        axis=None if j.get('type')=='fixed' else np.fromstring(j.find('axis').get('xyz'),sep=' ')
        if axis is not None: axis=axis/np.linalg.norm(axis)
        chain.append((j.get('name'),t,axis)); child=j.find('parent').get('link')
    assert child=='base_link'
    return list(reversed(chain))


def fk_jac(chain,q):
    t=np.eye(4); axes=[]; origins=[]; k=0
    for name,origin,axis in chain:
        t=t@origin
        if axis is not None:
            axes.append(t[:3,:3]@axis); origins.append(t[:3,3].copy())
            cross=skew(axis); rot=np.eye(4)
            rot[:3,:3]=np.eye(3)+math.sin(q[k])*cross+(1-math.cos(q[k]))*(cross@cross)
            t=t@rot; k+=1
    assert k==6
    return t,np.column_stack([np.cross(a,t[:3,3]-o) for a,o in zip(axes,origins)]),np.column_stack(axes)


def objective(chain,target,weight=1.):
    def both(q):
        actual,jp,jw=fk_jac(chain,q)
        phi=Rotation.from_matrix(target[:3,:3].T@actual[:3,:3]).as_rotvec()
        theta=np.linalg.norm(phi); cross=skew(phi)
        coeff=1/12 if theta<1e-5 else (1-.5*theta/math.tan(.5*theta))/theta**2
        inv=np.eye(3)-.5*cross+coeff*cross@cross
        return np.r_[actual[:3,3]-target[:3,3],weight*phi],np.vstack([jp,weight*inv@target[:3,:3].T@jw])
    return lambda q:both(q)[0],lambda q:both(q)[1]


def branch_trace(target,q6):
    source,start=inspect.getsourcelines(analytic.solve_ee_link_ik)
    capture={start+i:'shoulder' if 'if radius_squared <' in line else 'wrist' if 'if wrist_value <' in line else 'elbow' for i,line in enumerate(source) if any(s in line for s in ('if radius_squared <','if wrist_value <','if c3 <'))}
    rows=[]
    def trace(frame,event,arg):
        if frame.f_code is analytic.solve_ee_link_ik.__code__ and event=='line' and frame.f_lineno in capture:
            scope=frame.f_locals; stage=capture[frame.f_lineno]
            keys={'shoulder':['radius_squared','radius','A','B'],'wrist':['q1','wrist_value'],'elbow':['q1','q5','q6','s5','p13x','p13y','c3']}[stage]
            row={'stage':stage,**{k:float(scope[k]) for k in keys if k in scope}}
            row['rejected']=scope['radius_squared']<analytic.D4**2 if stage=='shoulder' else abs(scope['wrist_value'])>1 if stage=='wrist' else abs(scope['c3'])>1
            if stage=='elbow': row['planar_radius_m']=math.hypot(scope['p13x'],scope['p13y']); row['max_planar_reach_m']=abs(analytic.A2)+abs(analytic.A3)
            rows.append(row)
        return trace
    sys.settrace(trace)
    try: solutions=analytic.solve_tcp_ik(target,q6_des=q6)
    finally: sys.settrace(None)
    return {'q6_des_rad':q6,'returned_branches':solutions,'trace':rows}


def main():
    previous=json.loads((ROOT/'results/case2/endpoint_ik/endpoint_ik_opposite_report.json').read_text())
    reference=[r for r in previous['endpoints'] if r['robot']=='UR5e' and r['task']=='P6' and r['variant']=='nominal']
    grasp=next(r for r in reference if r['endpoint']=='grasp')
    immutable=[ROOT/analytic.__file__,ROOT/audit.__file__,ROOT/audit.UR_CFG.urdf_path,ROOT/'scripts/case2/diagnostics/preview_case2_dual_robot_cell.py',audit.SPEC_V2_PATH]
    hashes={str(f.relative_to(ROOT)):digest(f) for f in immutable}
    chain=urdf_chain(ROOT/audit.UR_CFG.urdf_path)
    scene=audit.build_case2_static_scene('v2'); tasks,frames=audit.endpoint_tasks(scene)
    task=next(t for t in tasks if t['robot']=='UR5e' and t['part']=='P6' and t['variant']=='nominal')
    records={r['id']:r for r in json.loads((ROOT/frames['manifest_path']).read_text())['parts']}
    tool_path=ROOT/json.loads((ROOT/'assets/case2/task_frames/fanuc_lateral_candidates_v2.json').read_text())['tool_config']
    tool=json.loads(tool_path.read_text()); helper=audit.home_helpers(); base=audit.base_transform('opposite','UR5e')
    report={'schema':'case2_p6_independent_ik_v1','scope':['pre_grasp','retreat_pick'],'branch':subprocess.check_output(['git','branch','--show-current'],cwd=ROOT,text=True).strip(),'T_world_base':base.tolist(),'T_base_world':np.linalg.inv(base).tolist(),'reference_grasp':{k:grasp[k] for k in ('target_TCP_world','target_TCP_base','selected_solution','selected_solution_residual')},'method':{'solver':'scipy least_squares TRF, independent URDF-derived FK and geometric Jacobian; no analytic IK seeds except recorded passing grasp configurations','seed_sequence':'HOME, midpoint, 4 recorded grasp branches, 32 unscrambled Sobol points (skip all-zero corner)','bounds':'exact inclusive URDF arm limits','max_nfev':600,'ftol':1e-12,'xtol':1e-12,'gtol':1e-12,'position_tolerance_m':audit.SEARCH['position_tolerance_m'],'orientation_tolerance_rad':audit.SEARCH['orientation_tolerance_rad'],'orientation_weight_m_per_rad':1.},'software':{'scipy':importlib.metadata.version('scipy'),'numpy':np.__version__,'pybullet':importlib.metadata.version('pybullet')},'input_sha256':{**scene['source_sha256'],**hashes},'endpoints':[],'conclusion_policy':'Finite deterministic numerical failure is not proof of physical unreachability; analytic branch exclusions are recorded for this exact model only.'}
    with temporary_derivative(Path.home()/'Downloads/fanuc_crx_10ia_l.urdf',Path.home()/'Downloads/visual.zip',tool_config_path=tool_path) as (path,metadata):
        temp=path.parent; report['proxy_build']=metadata
        with direct_connection() as client:
            loaded=load_case2_static_scene(scene); robots=helper.load_home_robots('opposite',path,client)
            report['mapping']=audit.validate_mapping('opposite',robots,tool)
            active=robots['UR5e']; limits=audit.joint_limits(active); low,high=np.array(limits).T
            seeds=[np.array(active['home_joints_rad']),(low+high)/2]+[np.array(s['joints_rad']) for s in grasp['solutions']]
            seeds+=list(qmc.Sobol(6,scramble=False).random_base2(6)[1:33]*(high-low)+low)
            report['seed_joints_rad']=[q.tolist() for q in seeds]
            # Check independent chain against custom FK and Bullet, and validate Jacobian.
            checks=[]
            for q in seeds[:6]:
                own,jp,jw=fk_jac(chain,q); audit.set_joints(active,q)
                checks.append({'joints_rad':q.tolist(),'custom_FK':audit.pose_error(own,audit.forward_kinematics_tcp(q)),'Bullet_FK':audit.pose_error(base@own,link_transform(active['body'],active['tcp_link_index']))})
            report['independent_FK_checks']=checks
            for endpoint in report['scope']:
                target=np.array(task['waypoints'][endpoint]['world_transform']); target_base=np.linalg.inv(base)@target
                old=next(r for r in reference if r['endpoint']==endpoint)
                assert np.array_equal(target,np.array(old['target_TCP_world']))
                context=audit.reset_endpoint(scene,loaded,robots,task,endpoint,records)
                row={'endpoint':endpoint,'target_TCP_world':target.tolist(),'target_TCP_base':target_base.tolist(),'target_ee_link_base':analytic.tcp_to_ee_link_transform(target_base).tolist(),'delta_world_from_grasp_m':(target[:3,3]-np.array(grasp['target_TCP_world'])[:3,3]).tolist(),'orientation_delta_from_grasp_rad':audit.pose_error(target,grasp['target_TCP_world'])['orientation_error_rad'],'analytic':[branch_trace(target_base,v) for v in audit.SEARCH['ur5e_singular_q6_des_rad']],'piece_state':context,'attempts':[]}
                fun,jac=objective(chain,target_base)
                qcheck=seeds[0]; eps=1e-6; fd=np.column_stack([(fun(qcheck+np.eye(6)[i]*eps)-fun(qcheck-np.eye(6)[i]*eps))/(2*eps) for i in range(6)])
                row['Jacobian_max_abs_error_vs_central_difference']=float(np.max(np.abs(fd-jac(qcheck))))
                for i,seed in enumerate(seeds):
                    result=least_squares(fun,seed,jac=jac,bounds=(low,high),max_nfev=600,ftol=1e-12,xtol=1e-12,gtol=1e-12)
                    q=result.x; own,_,_=fk_jac(chain,q); audit.set_joints(active,q)
                    bullet=link_transform(active['body'],active['tcp_link_index'])
                    residual=audit.pose_error(bullet,target); own_error=audit.pose_error(base@own,target)
                    trial={'seed_index':i,'joints_rad':q.tolist(),'solver_status':int(result.status),'solver_message':result.message,'nfev':int(result.nfev),'optimality':float(result.optimality),'FK_residual':residual,'independent_FK_residual':own_error,'FK_TCP_world':bullet.tolist(),'within_limits':audit.in_limits(q,limits),'joint_limit_margin_rad':np.minimum(q-low,high-q).tolist(),'rejection_reasons':[]}
                    if not trial['within_limits']: trial['rejection_reasons'].append('joint_limits')
                    if residual['position_error_m']>audit.SEARCH['position_tolerance_m']: trial['rejection_reasons'].append('FK_position_above_0.0001_m')
                    if residual['orientation_error_rad']>audit.SEARCH['orientation_tolerance_rad']: trial['rejection_reasons'].append('FK_orientation_above_0.001_rad')
                    # Also inspect collisions of rejected approximate candidates; never call them solutions.
                    p.performCollisionDetection(); trial['collisions']=audit.collision_check(scene,loaded,robots,task,context)
                    if not trial['collisions']['collision_free']: trial['rejection_reasons'].append('unexpected_collision: see collisions.unexpected')
                    trial['accepted']=not trial['rejection_reasons']; row['attempts'].append(trial)
                row['valid_solution_count']=sum(t['accepted'] for t in row['attempts'])
                best=min(row['attempts'],key=lambda t:t['independent_FK_residual']['position_error_m']**2+t['independent_FK_residual']['orientation_error_rad']**2)
                row['best_seed_index']=best['seed_index']; row['best_residual']=best['FK_residual']
                report['endpoints'].append(row)
                print(endpoint,'valid',row['valid_solution_count'],'best',row['best_residual'],flush=True)
    report['frames_identical']=np.array_equal(np.array(report['endpoints'][0]['target_TCP_world']),np.array(report['endpoints'][1]['target_TCP_world']))
    report['grasp_analytic_trace']=branch_trace(np.array(grasp['target_TCP_base']),0.)
    # Proposal only: mathematical reach margin for an unchanged target and hypothetical base, no scene/base mutation.
    direction=np.array(grasp['target_TCP_world'])[:2,3]-base[:2,3]; direction/=np.linalg.norm(direction)
    delta=np.r_[.020*direction,0.]; proposed=base.copy(); proposed[:3,3]+=delta
    proposal={'translation_world_m':delta.tolist(),'proposed_UR5e_base_xyz_m':proposed[:3,3].tolist(),'yaw_unchanged_rad':helper.base_poses('opposite')[0][1][2],'not_applied':True,'Fanuc_unchanged':True,'frames_unchanged':True,'verification_pending':'all 42 endpoints, HOME and subsequent motion checks','analytic_geometry_only':[]}
    for endpoint in report['endpoints']:
        trace=branch_trace(np.linalg.inv(proposed)@np.array(endpoint['target_TCP_world']),0.)
        proposal['analytic_geometry_only'].append({'endpoint':endpoint['endpoint'],**trace})
    report['base_proposal']=proposal
    report['cleanup']={'temporary_directory_removed':not temp.exists(),'clients_disconnected':not bool(p.isConnected(0))}
    report['immutable_hashes_unchanged']=all(digest(ROOT/f)==h for f,h in hashes.items())
    assert report['immutable_hashes_unchanged']
    output=ROOT/'results/case2/endpoint_ik/p6_opposite_independent_diagnostic.json'
    output.write_text(json.dumps(report,indent=2,allow_nan=False,default=lambda v:v.item() if isinstance(v,np.generic) else v.tolist())+'\n',encoding='utf-8')
    print('REPORT',output,flush=True)

if __name__=='__main__': main()
