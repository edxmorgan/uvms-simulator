from copy import deepcopy
import json
from pathlib import Path
import pytest
from bringup import model_store as s


@pytest.fixture
def baseline():
    return json.loads((Path(__file__).parents[2]/'uvms-simlab/resource/dynamics_profiles/dory_alpha.json').read_text())


def report(model,group):
    v,a,g=s.model_arrays(model['profile']);p=v[:27] if group=='vehicle' else g
    if group=='arm':p=sum(([a[j]]+a[4+3*j:7+3*j]+a[16+6*j:22+6*j]+[a[40+j],a[44+j]] for j in range(4)),[])
    return dict(schema_version=1,robot=model['robot'],subsystem=group,state='complete',validated=True,
        estimator='kinematic_kalman',feedback_controller='PID',model_free_control=True,hardware=False,
        session_id=group,diagnostic=dict(retained_valid=True,retained_parameters=p,model_context=a[56:59]+a[63:75]))


def test_one_store_round_trip_and_identity(baseline,tmp_path):
    m=s.fresh_model('robot_1_',dict(vehicle=False,manipulator=False),baseline)
    for group in s.GROUPS:m=s.merge_report(m,report(m,group))
    m['revision']=1;s.write_store(m,tmp_path)
    loaded=s.read_store('robot_1_',m['hardware'],tmp_path)
    assert all(loaded['calibrated'].values())
    assert loaded['profile']==baseline
    assert s.read_store('robot_1_',dict(vehicle=True,manipulator=False),tmp_path) is None
    data=json.loads(Path(loaded['store_file']).read_text());data['profile']['vehicle']['m_x_du']*=2
    Path(loaded['store_file']).write_text(json.dumps(data))
    with pytest.raises(ValueError):s.read_store('robot_1_',m['hardware'],tmp_path)


@pytest.mark.parametrize('field,value',[('validated',False),('state','unvalidated'),('hardware',True),
    ('robot','other_'),('feedback_controller','InvDyn'),('model_free_control',False),('estimator','disturbance_ekf')])
def test_unvalidated_or_wrong_provenance_cannot_be_applied(baseline,field,value):
    m=s.fresh_model('robot_1_',dict(vehicle=False,manipulator=False),baseline);r=report(m,'vehicle');r[field]=value
    with pytest.raises(ValueError):s.merge_report(m,r)
    assert not any(m['calibrated'].values())


def test_normal_pid_report_requires_preserved_configuration_and_measured_inputs(baseline):
    from hashlib import sha256
    m=s.fresh_model('robot_1_',dict(vehicle=False,manipulator=True),baseline)
    r=report(m,'arm');r.update(hardware=True,model_free_control=False,
        feedback_configuration_preserved=True,identification_state_source='raw_sensor_observations',
        identification_input_source='measured_motor_current_to_torque',
        feedback_configuration=dict(controller='PID',parameters=dict(calibration_feedback_only=False,arm_kp=[10.,19.,19.,4.,1000.])))
    r['feedback_configuration_sha256']=sha256(json.dumps(r['feedback_configuration'],sort_keys=True,separators=(',',':'),allow_nan=False).encode()).hexdigest()
    assert s.merge_report(m,r)['calibrated']['arm']
    for field,value in [('feedback_configuration_preserved',False),('feedback_configuration_sha256','bad'),
                        ('identification_input_source','commanded_reference_torque'),('identification_state_source','disturbance_ekf')]:
        changed=deepcopy(r);changed[field]=value
        with pytest.raises(ValueError):s.merge_report(m,changed)
    changed=deepcopy(r);changed['feedback_configuration']['parameters']['arm_kp'][0]=20.
    with pytest.raises(ValueError):s.merge_report(m,changed)


def test_atomic_write_failure_preserves_previous_model(baseline,tmp_path,monkeypatch):
    m=s.fresh_model('robot_1_',dict(vehicle=False,manipulator=False),baseline);m['revision']=1
    path=Path(s.write_store(m,tmp_path));previous=path.read_bytes();m['revision']=2
    def fail(*args):raise OSError('disk failure')
    monkeypatch.setattr(s.os,'replace',fail)
    with pytest.raises(OSError):s.write_store(m,tmp_path)
    assert path.read_bytes()==previous
    assert list(path.parent.glob('.active-*'))==[]


def description():
    return '''<robot><ros2_control name="v"><hardware><plugin>SimVehicleSystemMultiInterfaceHardware</plugin><param name="state_estimator">disturbance_ekf</param></hardware><gpio name="robot_1_IOs"/></ros2_control><ros2_control name="a"><hardware><plugin>SimReachSystemMultiInterfaceHardware</plugin><param name="state_estimator">disturbance_ekf</param></hardware><gpio name="robot_1__arm_IOs"/></ros2_control></robot>'''


def test_bare_ekf_launch_waits_for_calibration_instead_of_requiring_report_paths(baseline,tmp_path,monkeypatch):
    monkeypatch.setattr(s.Path,'home',lambda:tmp_path)
    xml,mode,models=s.launch_models(description(),'disturbance_ekf','[]',baseline)
    assert mode=='kinematic_kalman'
    assert 'calibrated_vehicle_parameters' not in xml
    m=models[0]
    for group in s.GROUPS:m=s.merge_report(m,report(m,group))
    m['revision']=2;s.write_store(m)
    xml,mode,loaded=s.launch_models(description(),'disturbance_ekf','[]',baseline)
    assert mode=='disturbance_ekf'
    assert 'calibrated_vehicle_parameters' in xml and 'calibrated_arm_parameters' in xml
    assert loaded[0]['sha256']==m['sha256']


def test_concurrent_session_cannot_overwrite_newer_model(baseline,tmp_path):
    m=s.fresh_model('robot_1_',dict(vehicle=False,manipulator=False),baseline);m['revision']=1
    s.write_store(m,tmp_path,expected_revision=0)
    other=deepcopy(m);other['revision']=2;s.write_store(other,tmp_path,expected_revision=1)
    m['revision']=3
    with pytest.raises(ValueError,match='another session'):s.write_store(m,tmp_path,expected_revision=1)
    assert s.read_store(m['robot'],m['hardware'],tmp_path)['revision']==2


def test_hardware_configurations_have_independent_models(baseline,tmp_path):
    for vehicle in (False,True):
        for arm in (False,True):
            hardware=dict(vehicle=vehicle,manipulator=arm)
            m=s.fresh_model('robot_real_',hardware,baseline);m['revision']=1
            s.write_store(m,tmp_path,expected_revision=0)
    assert len(list(tmp_path.glob('robot_real_/*/active.json')))==4
    for vehicle in (False,True):
        for arm in (False,True):
            hw=dict(vehicle=vehicle,manipulator=arm)
            assert s.read_store('robot_real_',hw,tmp_path)['hardware']==hw


def test_legacy_model_migrates_only_to_its_matching_configuration(baseline,tmp_path):
    hw=dict(vehicle=False,manipulator=True)
    m=s.fresh_model('robot_real_',hw,baseline);m['revision']=7
    legacy=s.store_path(m['robot'],tmp_path);legacy.parent.mkdir(parents=True)
    original=json.dumps(m);legacy.write_text(original)
    assert s.read_store(m['robot'],dict(vehicle=True,manipulator=True),tmp_path) is None
    loaded=s.read_store(m['robot'],hw,tmp_path)
    assert loaded['revision']==7 and loaded['profile']==m['profile']
    assert Path(loaded['store_file'])==s.store_path(m['robot'],tmp_path,hw)
    assert legacy.read_text()==original


def test_physical_launch_does_not_admit_mixed_setup_legacy_model(baseline,tmp_path,monkeypatch):
    monkeypatch.setattr(s.Path,'home',lambda:tmp_path)
    mixed=dict(vehicle=False,manipulator=True)
    m=s.fresh_model('robot_1_',mixed,baseline);m['revision']=8
    m['calibrated']={g:True for g in s.GROUPS}
    m['profile']['vehicle']['m_x_du']*=2;m['sha256']=s.model_digest(m['profile'])
    legacy=s.store_path(m['robot']);legacy.parent.mkdir(parents=True)
    legacy.write_text(json.dumps(m))
    physical=description().replace('SimVehicleSystemMultiInterfaceHardware','BlueRovSystemMultiInterfaceHardware').replace('SimReachSystemMultiInterfaceHardware','ReachSystemMultiInterfaceHardware')
    _,mode,models=s.launch_models(physical,'kinematic_kalman','[]',baseline)
    assert mode=='kinematic_kalman'
    assert models[0]['hardware']==dict(vehicle=True,manipulator=True)
    assert not any(models[0]['calibrated'].values())
    assert models[0]['profile']==baseline
    assert json.loads(legacy.read_text())==m
