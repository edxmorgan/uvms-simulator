"""One persistent nominal model per robot; independent of simulated plant truth."""
from copy import deepcopy
from hashlib import sha256
import json
import math
import os
from pathlib import Path
import tempfile
import fcntl

VEHICLE_FIELDS = ('m_x_du','m_y_dv','m_z_dw','mz_g_x_dq','mz_g_y_dp','mz_g_k_dv','mz_g_m_du',
 'i_x_k_dp','i_y_m_dq','i_z_n_dr','weight','buoyancy','x_g_weight_minus_x_b_buoyancy',
 'y_g_weight_minus_y_b_buoyancy','z_g_weight_minus_z_b_buoyancy','x_u','y_v','z_w','k_p','m_q','n_r',
 'x_uu','y_vv','z_ww','k_pp','m_qq','n_rr')
ARM_FIELDS=(('link_masses',4),('link_first_moments',12),('link_inertias',24),('viscous_friction',4),
 ('coulomb_friction',4),('static_friction',4),('stribeck_velocity',4),('gravity_vector',3),
 ('payload_com',3),('payload_mass',1),('base_pose',6),('world_pose',6))
GROUPS=('vehicle','arm','gripper')

def qualified_calibration_feedback(report):
    """Legacy feedback-only PID or preserved PID with recorded sensor inputs."""
    if report.get('model_free_control') is True:return True
    configuration=report.get('feedback_configuration',{})
    try:
        fingerprint=sha256(json.dumps(configuration,sort_keys=True,separators=(',',':'),allow_nan=False).encode()).hexdigest()
    except (ValueError,TypeError):return False
    source=('measured_motor_current_to_torque' if report.get('hardware') is True and report.get('subsystem')=='arm'
            else 'applied_actuator_input')
    return (report.get('model_free_control') is False
            and report.get('feedback_configuration_preserved') is True
            and configuration.get('controller')=='PID'
            and configuration.get('parameters',{}).get('calibration_feedback_only') is False
            and report.get('feedback_configuration_sha256')==fingerprint
            and report.get('identification_state_source')=='raw_sensor_observations'
            and report.get('identification_input_source')==source)

def values(value,size):
    result=list(value) if isinstance(value,(list,tuple)) else [value]
    if len(result)!=size or any(isinstance(x,bool) or not isinstance(x,(int,float)) or not math.isfinite(x) for x in result):
        raise ValueError(f'Model field requires {size} finite numbers')
    return [float(x) for x in result]

def model_arrays(profile):
    if profile.get('use_coupled_dynamics',False):
        raise ValueError('Active model requires uncoupled parameter blocks')
    a,v=profile['manipulator'],profile['vehicle']
    arm=sum((values(a[k],n) for k,n in ARM_FIELDS),[])+values(a['tip_offset_pose'],6)
    vehicle=[values(v[k],1)[0] for k in VEHICLE_FIELDS]+values(v['current_velocity'],6)
    grip=[values(a[k],1)[0] for k in ('endeffector_mass','endeffector_damping','endeffector_stiffness')]
    if any(values(a['payload_inertia'],3)):
        raise ValueError('Active model does not represent payload inertia')
    return vehicle,arm,grip

def model_digest(profile):
    model_arrays(profile)
    return sha256(json.dumps(profile,sort_keys=True,separators=(',',':'),allow_nan=False).encode()).hexdigest()

def store_path(prefix,root=None,hardware=None):
    if not prefix or any(x not in 'abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_-' for x in prefix):
        raise ValueError('Invalid robot model identity')
    directory=(Path(root) if root else Path.home()/'.config'/'uvms'/'models')/prefix
    if hardware is not None:
        if set(hardware)!= {'vehicle','manipulator'} or any(type(v) is not bool for v in hardware.values()):
            raise ValueError('Invalid active model hardware identity')
        directory=directory/f'vehicle_{"hardware" if hardware["vehicle"] else "sim"}__arm_{"hardware" if hardware["manipulator"] else "sim"}'
    return directory/'active.json'

def read_store(prefix,hardware,root=None):
    path=store_path(prefix,root,hardware)
    legacy=False
    if not path.exists():
        path=store_path(prefix,root)
        if not path.exists():return None
        legacy=True
    data=json.loads(path.read_text())
    if (data.get('schema_version')!=1 or data.get('robot')!=prefix
        or data.get('sha256')!=model_digest(data['profile'])
        or not isinstance(data.get('revision'),int) or not 0<data['revision']<2**53
        or set(data.get('calibrated',{}))!=set(GROUPS)
        or any(type(x) is not bool for x in data['calibrated'].values())):
        raise ValueError(f'Invalid active model: {path}')
    if data.get('hardware')!=hardware:
        if legacy:return None
        raise ValueError(f'Active model hardware identity differs from its storage location: {path}')
    if legacy:
        # Preserve the original file, including its provenance. A different
        # configuration starts independently rather than importing this model.
        write_store(data,root,expected_revision=0)
        path=store_path(prefix,root,hardware)
    data['store_file']=str(path)
    return data

def write_store(data,root=None,expected_revision=None):
    path=store_path(data['robot'],root,data['hardware']);path.parent.mkdir(parents=True,exist_ok=True)
    payload=deepcopy(data);payload.pop('store_file',None)
    if payload['sha256']!=model_digest(payload['profile']):raise ValueError('Active model hash mismatch')
    with (path.parent/'.lock').open('a+') as lock:
        fcntl.flock(lock.fileno(),fcntl.LOCK_EX)
        previous=json.loads(path.read_text()) if path.exists() else {'revision':0}
        if expected_revision is not None and previous.get('revision')!=expected_revision:
            raise ValueError('Active model changed in another session; motion remains disabled until resynchronized')
        fd,name=tempfile.mkstemp(prefix='.active-',suffix='.json',dir=path.parent)
        try:
            with os.fdopen(fd,'w') as stream:
                json.dump(payload,stream,indent=2,allow_nan=False);stream.flush();os.fsync(stream.fileno())
            os.replace(name,path)
            directory=os.open(path.parent,os.O_RDONLY)
            try:os.fsync(directory)
            finally:os.close(directory)
        finally:
            if os.path.exists(name):os.unlink(name)
    return str(path)


def fresh_model(prefix,hardware,profile):
    return dict(schema_version=1,robot=prefix,hardware=hardware,revision=0,profile=deepcopy(profile),
                sha256=model_digest(profile),calibrated={g:False for g in GROUPS},sources={},
                state_estimator='kinematic_kalman',vehicle_submerged_only=False)

def merge_report(model,report):
    group=report.get('subsystem');d=report.get('diagnostic',{})
    if (report.get('schema_version')!=1 or group not in GROUPS or report.get('robot')!=model['robot'] or report.get('state')!='complete'
        or report.get('validated') is not True or d.get('retained_valid') is not True
        or report.get('estimator')!='kinematic_kalman' or report.get('feedback_controller')!='PID'
        or not qualified_calibration_feedback(report)
        or report.get('hardware') is not model['hardware']['vehicle' if group=='vehicle' else 'manipulator']):
        raise ValueError('Apply requires a matching completed, validated PID/Kalman calibration')
    p=values(d.get('retained_parameters',[]),{'vehicle':27,'arm':48,'gripper':3}[group])
    out=deepcopy(model);profile=out['profile'];a=profile['manipulator']
    if group=='vehicle':
        profile['vehicle'].update(zip(VEHICLE_FIELDS,p));profile['vehicle']['current_velocity']=[0.]*6
        out['vehicle_submerged_only']=bool(d.get('retained_net_weight_only',False))
    elif group=='arm':
        context=values(d.get('model_context',[]),15)
        for j in range(4):
            a['link_masses'][j]=p[12*j]
            a['link_first_moments'][3*j:3*j+3]=p[12*j+1:12*j+4]
            a['link_inertias'][6*j:6*j+6]=p[12*j+4:12*j+10]
            a['viscous_friction'][j]=max(0.,p[12*j+10]);a['coulomb_friction'][j]=max(0.,p[12*j+11])
        a.update(gravity_vector=context[:3],base_pose=context[3:9],world_pose=context[9:],
                 payload_mass=0.,payload_inertia=[0.]*3,payload_com=[0.]*3,
                 static_friction=[0.]*4,stribeck_velocity=[0.]*4)
    else:
        a.update(endeffector_mass=p[0],endeffector_damping=max(0.,p[1]),endeffector_stiffness=max(0.,p[2]))
    out['calibrated'][group]=True
    out['sources'][group]=dict(report_file=report.get('report_file',''),session_id=report.get('session_id',''),
                              observations_sha256=report.get('observations_sha256',''))
    out['sha256']=model_digest(profile)
    return out


def launch_models(description,requested_mode,report_paths,baseline):
    """Resolve central models once for native startup and the frontend registry."""
    import xml.etree.ElementTree as ET
    root=ET.fromstring(description);identities={};components=[]
    for control in root.findall('ros2_control'):
        hardware=control.find('hardware')
        if hardware is None:continue
        plugin=hardware.findtext('plugin','')
        vehicle='Vehicle' in plugin or 'BlueRov' in plugin
        arm='Reach' in plugin
        if not (vehicle or arm):continue
        gpio=control.find('gpio')
        if gpio is None:raise ValueError('Active model requires a component identity')
        prefix=gpio.attrib['name'].removesuffix('IOs' if vehicle else '_arm_IOs')
        identities.setdefault(prefix,{})['vehicle' if vehicle else 'manipulator']='Sim' not in plugin
        components.append((prefix,vehicle,hardware))
    models={p:read_store(p,hw) or fresh_model(p,hw,baseline) for p,hw in identities.items()}
    paths=json.loads(report_paths)
    if not isinstance(paths,list):raise ValueError('calibration_reports must be a JSON list')
    for path in paths:
        report=json.loads(Path(path).expanduser().read_text());prefix=report.get('robot')
        if prefix not in models:raise ValueError('Calibration report robot is not in this launch')
        models[prefix]=merge_report(models[prefix],report)
    complete=bool(models) and all(all(m['calibrated'].values()) and not m['hardware']['manipulator'] for m in models.values())
    effective='disturbance_ekf' if requested_mode=='disturbance_ekf' and complete else 'kinematic_kalman'
    for prefix,vehicle,hardware in components:
        for param in hardware.findall('param'):
            if param.get('name')=='state_estimator':param.text=effective
        model=models[prefix];model['state_estimator']=effective
        if effective!='disturbance_ekf':continue
        v,a,g=model_arrays(model['profile'])
        data={'calibrated_vehicle_parameters':v[:27]} if vehicle else {
            'calibrated_arm_parameters':sum(([a[j]]+a[4+3*j:7+3*j]+a[16+6*j:22+6*j]+[a[40+j],a[44+j]] for j in range(4)),[]),
            'calibrated_gripper_parameters':g,'calibrated_arm_context':a[56:59]+a[63:75]}
        for name,value in data.items():ET.SubElement(hardware,'param',name=name).text=' '.join(map(str,value))
        ET.SubElement(hardware,'param',name='calibration_validated').text='true'
    return ET.tostring(root,encoding='unicode'),effective,list(models.values())
