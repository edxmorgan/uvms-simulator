"""Admit saved, independently validated calibration reports into EKF startup."""
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET
from .model_store import qualified_calibration_feedback


def calibrated_description(description, report_paths):
    paths = json.loads(report_paths)
    if not isinstance(paths, list) or not paths:
        raise ValueError('disturbance_ekf requires calibration_reports: a JSON list of validated calibration report paths')
    reports = {}
    for path in paths:
        report = json.loads(Path(path).expanduser().read_text())
        if (report.get('schema_version') != 1 or report.get('state') != 'complete'
                or report.get('validated') is not True or report.get('estimator') != 'kinematic_kalman'
                or report.get('feedback_controller') != 'PID' or not qualified_calibration_feedback(report)):
            raise ValueError(f'{path}: only a completed, validated Kalman calibration report may enable an EKF')
        diagnostic = report.get('diagnostic', {})
        subsystem = report.get('subsystem')
        count = {'vehicle': 27, 'arm': 48, 'gripper': 3}.get(subsystem)
        values = diagnostic.get('retained_parameters', [])
        if (count is None or len(values) != count or diagnostic.get('retained_valid') is not True
                or not all(isinstance(x, (float, int)) and not isinstance(x, bool) and math.isfinite(x) for x in values)):
            raise ValueError(f'{path}: missing finite validated model parameters')
        key = report.get('robot'), subsystem
        if key in reports:
            raise ValueError(f'Duplicate calibration report for {key}')
        reports[key] = report
    root = ET.fromstring(description)
    for control in root.findall('ros2_control'):
        hardware = control.find('hardware')
        if hardware is None:
            continue
        plugin = hardware.findtext('plugin', '')
        vehicle = 'Vehicle' in plugin or 'BlueRov' in plugin
        arm = 'Reach' in plugin
        if not vehicle and not arm:
            continue
        gpio = control.find('gpio')
        if gpio is None:
            raise ValueError('Calibration requires the component GPIO identity')
        prefix = gpio.attrib['name'].removesuffix('IOs' if vehicle else '_arm_IOs')
        simulated = 'Sim' in plugin
        groups = ('vehicle',) if vehicle else ('arm', 'gripper')
        for group in groups:
            report = reports.get((prefix, group))
            if report is None or report.get('hardware') is not (not simulated):
                raise ValueError(f'{prefix}/{group}: a matching validated {"simulation" if simulated else "hardware"} calibration report is required')
            diagnostic = report['diagnostic']
            ET.SubElement(hardware, 'param', name='calibrated_'+group+'_parameters').text = ' '.join(
                str(value) for value in diagnostic['retained_parameters'])
            if group == 'arm':
                context = diagnostic.get('model_context', [])
                if len(context) != 15 or not all(isinstance(x, (float, int)) and math.isfinite(x) for x in context):
                    raise ValueError('Arm calibration requires its gravity and mounting context')
                ET.SubElement(hardware, 'param', name='calibrated_arm_context').text = ' '.join(map(str, context))
        ET.SubElement(hardware, 'param', name='calibration_validated').text = 'true'
    return ET.tostring(root, encoding='unicode')
