from pathlib import Path
import subprocess
import numpy as np
from ament_index_python.packages import get_package_share_directory
from ur5_grasp.kinematics import Kinematics


def test_official_ur5_ik_reaches_both_task_positions():
    model=Path(__file__).parents[1]/'config/ur5_gripper.urdf.xacro'
    xml=subprocess.check_output(['xacro',str(model),'name:=ur','ur_type:=ur5'],text=True)
    ik=Kinematics(xml); seed=[0,-1.3,1.6,-1.8,-1.57,0]
    for target in [[.45,.2,.441],[.45,.2,.281],[.45,-.2,.445],[.45,-.2,.285]]:
        seed=ik.solve(target,seed)
        assert np.linalg.norm(ik.forward(seed)[:3,3]-target)<.001


def test_unreachable_target_is_rejected_before_execution():
    import pytest
    model=Path(__file__).parents[1]/'config/ur5_gripper.urdf.xacro'
    ik=Kinematics(subprocess.check_output(['xacro',str(model),'name:=ur','ur_type:=ur5'],text=True))
    with pytest.raises(ValueError): ik.solve([5,0,1],[0,-1.3,1.6,-1.8,-1.57,0])


def test_committed_grasp_configuration_and_invalid_motion():
    import pytest
    import yaml
    from ur5_grasp.experiment import validate
    config=yaml.safe_load((Path(__file__).parents[1]/'config/grasp.yaml').read_text())
    validate(config)
    for value in ['4.0.0',0,float('nan')]:
        with pytest.raises(ValueError): validate({**config,'motion_seconds':value})
    with pytest.raises(ValueError): validate({**config,'clearance':-.1})
