"""Regressions for selectable orchard mechanics, geometry and task Jacobian."""
from pathlib import Path
import struct
import xml.etree.ElementTree as ET
import numpy as np
from pieas_orchard.world import robot_description, build_world, load_config
from pieas_orchard.dynamics import task_metrics

ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT.parent/'pieas_arm_description/urdf/pieas_control.urdf.in'
CONFIG = load_config(ROOT/'config/orchard.yaml')


def test_gripper_selection(tmp_path):
    for tool in ('finger', 'suction'):
        root = ET.fromstring(robot_description(SOURCE, CONFIG, tool, tmp_path, ROOT/'config/rg2_inertials.xml'))
        assert (root.find("joint[@name='rg2_left_joint']") is not None) == (tool=='finger')
        assert (root.find(".//visual[@name='suction_cup_visual']") is not None) == (tool=='suction')
        assert ET.fromstring(build_world(CONFIG,tool)).find('.//gripper').text == tool
    total = sum(struct.unpack_from('<I', item.read_bytes(), 80)[0] for item in tmp_path.glob('*.stl'))
    assert total == 9671


def test_static_effort_and_rank_loss():
    def vertical_slide(q):
        transform=np.eye(4)
        transform[2,3]=q[0]
        return transform
    sigma, effort=task_metrics(vertical_slide,np.zeros(6),.025)
    assert sigma == 0.
    np.testing.assert_allclose(effort,[.24525,0,0,0,0,0])
