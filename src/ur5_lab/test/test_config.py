from pathlib import Path
import yaml
import pytest
from ur5_lab.experiment import validate


def test_project_configuration_is_executable():
    config = yaml.safe_load((Path(__file__).parents[1] / 'config/experiment.yaml').read_text())
    assert validate(config)['joint_names'][0] == 'shoulder_pan_joint'


def test_rejects_incomplete_joint_target():
    config = {'joint_names': list('abcdef'), 'target_positions': [0.0], 'home_positions': [0.0] * 6, 'duration_seconds': 6, 'pause_seconds': 4}
    with pytest.raises(ValueError):
        validate(config)
