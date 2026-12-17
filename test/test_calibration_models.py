import json
import xml.etree.ElementTree as ET
import pytest
from bringup.calibration_models import calibrated_description

DESCRIPTION='''<robot name="test"><ros2_control name="vehicle"><hardware><plugin>package/SimVehicleHardware</plugin></hardware><gpio name="robot_1_IOs"/></ros2_control><ros2_control name="arm"><hardware><plugin>package/SimReachHardware</plugin></hardware><gpio name="robot_1__arm_IOs"/></ros2_control></robot>'''


def reports(tmp_path):
    paths=[]
    for subsystem,count in [('vehicle',27),('arm',48),('gripper',3)]:
        report=dict(schema_version=1,state='complete',validated=True,estimator='kinematic_kalman', feedback_controller='PID', model_free_control=True,
                    robot='robot_1_',subsystem=subsystem,hardware=False,
                    diagnostic=dict(retained_valid=True,retained_parameters=[1.]*count,model_context=[0.]*15))
        path=tmp_path/f'{subsystem}.json';path.write_text(json.dumps(report));paths.append(str(path))
    return paths


def test_ekf_requires_all_matching_validated_calibrations(tmp_path):
    with pytest.raises(ValueError,match='requires calibration_reports'):
        calibrated_description(DESCRIPTION,'[]')
    paths=reports(tmp_path)
    result=ET.fromstring(calibrated_description(DESCRIPTION,json.dumps(paths)))
    assert len(result.findall('.//param[@name="calibration_validated"]'))==2
    assert len(result.find('.//param[@name="calibrated_arm_parameters"]').text.split())==48
    with pytest.raises(ValueError,match='gripper'):
        calibrated_description(DESCRIPTION,json.dumps(paths[:2]))


@pytest.mark.parametrize('field,value',[('validated',False),('state','cancelled'),('estimator','disturbance_ekf'),('hardware',True),('robot','other')])
def test_unvalidated_or_wrong_context_reports_cannot_admit_ekf(tmp_path,field,value):
    paths=reports(tmp_path)
    report=json.loads(open(paths[0]).read());report[field]=value
    open(paths[0],'w').write(json.dumps(report))
    with pytest.raises(ValueError):
        calibrated_description(DESCRIPTION,json.dumps(paths))
