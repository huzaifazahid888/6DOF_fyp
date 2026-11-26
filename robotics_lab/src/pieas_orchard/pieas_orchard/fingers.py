"""Reduced parallel-jaw mechanism using the original saved RG2 visual triangles."""
import copy
import hashlib
import struct
import xml.etree.ElementTree as ET
from pathlib import Path

# Saved V-REP visible shape order: left1, left0, right1, right0, left2, right2, base.
FACETS = [('left', 700), ('left', 376), ('right', 700), ('right', 376),
          ('left', 380), ('right', 380), ('housing', 6759)]
VISUAL_SHA256 = 'f02965484ec68bdb6723afa98720d88b72917438707d188b94db0125e611b510'


def split_visual(source, directory):
    data = source.read_bytes()
    if hashlib.sha256(data).hexdigest() != VISUAL_SHA256:
        raise ValueError('RG2 mesh differs from the original export. Recheck facet groups.')
    groups = {name: bytearray() for name, _ in FACETS}
    offset = 84
    for name, count in FACETS:
        end = offset + count * 50
        groups[name].extend(data[offset:end])
        offset = end
    paths = {}
    for name, triangles in groups.items():
        path = directory / ('rg2_' + name + '.stl')
        path.write_bytes(data[:80] + struct.pack('<I', len(triangles)//50) + triangles)
        paths[name] = path.resolve().as_uri()
    return paths


def box(link, centre, size, name):
    col = ET.SubElement(link, 'collision', name=name)
    ET.SubElement(col, 'origin', xyz=centre)
    ET.SubElement(ET.SubElement(col, 'geometry'), 'box', size=size)


def finger_model(source, directory, config, inertials):
    root = ET.parse(source).getroot()
    # gz_ros2_control seeds the simulated encoder and the joint's physics pose.
    # Swing the open jaws to the clear side of the rail before enabling motion.
    initial = root.find("ros2_control/joint[@name='joint_2']/state_interface[@name='position']/param[@name='initial_value']")
    initial.text = str(config['startup_yaw_rad'])
    palm = root.find("link[@name='rg2_link']")
    visual = copy.deepcopy(palm.find('visual'))
    paths = split_visual(Path(source).parents[1]/'meshes/rg2_visual.stl', directory)
    for item in list(palm):
        palm.remove(item)
    masses = ET.parse(inertials).getroot()
    for name, uri in paths.items():
        link = palm if name == 'housing' else ET.SubElement(root, 'link', name='rg2_'+name)
        drawing = copy.deepcopy(visual)
        drawing.set('name', name+'_visual')
        drawing.find('geometry/mesh').set('filename', uri)
        link.append(drawing)
        link.append(masses.find(f"link[@name='{name}']/inertial"))
        if name == 'housing':
            box(link, '.001 -.001 .052', '.067 .048 .125', 'palm')
            continue
        sign = -1 if name == 'left' else 1
        # Zero joint travel is fully open. Both positive coordinates close inward.
        half = config['half_open_m']
        joint_name = 'rg2_'+name+'_joint'
        joint = ET.SubElement(root, 'joint', name=joint_name, type='prismatic')
        ET.SubElement(joint, 'parent', link='rg2_link')
        ET.SubElement(joint, 'child', link='rg2_'+name)
        ET.SubElement(joint, 'origin', xyz=f'{sign*half} 0 0')
        ET.SubElement(joint, 'axis', xyz=f'{-sign} 0 0')
        ET.SubElement(joint, 'limit', lower='0', upper=str(half-.0005),
                      effort=str(config['force_limit_n']), velocity=str(config['speed_m_s']))
        ET.SubElement(joint, 'dynamics', damping='1.0')
        box(link, f'{.00153+sign*.002} -.000096 .194', '.004 .017 .020', 'pad')
        box(link, f'{.00153+sign*.011} -.000096 .148', '.012 .016 .072', 'knuckle')
        gz = ET.SubElement(root, 'gazebo', reference='rg2_'+name)
        for tag in ('mu1', 'mu2'):
            ET.SubElement(gz, tag).text = str(config['pad_friction'])
        state = ET.SubElement(root.find('ros2_control'), 'joint', name=joint_name)
        for field in ('position', 'velocity'):
            ET.SubElement(state, 'state_interface', name=field)
    return root


def trellis_candidates(solver, xyz, current):
    """Keep the two open jaws on opposite sides along the row (world Y)."""
    import numpy as np
    from scipy.optimize import least_squares

    # tool0 is fixed to the palm. The jaw slides along the palm X axis.
    tcp_to_palm = np.linalg.inv(solver.chain[-1][2])
    def residual(q):
        tcp = solver.forward(q)
        jaw_x = (tcp @ tcp_to_palm)[0, 0]
        return np.r_[tcp[:3, 3]-xyz, .15*(tcp[:3, 2]-[0, 0, 1]), .15*jaw_x]

    rng = np.random.default_rng(42)
    seeds = [np.clip(current, solver.lower, solver.upper)]
    seeds.extend(rng.uniform(solver.lower, solver.upper) for _ in range(10))
    for seed in seeds:
        result = least_squares(residual, seed, bounds=(solver.lower, solver.upper),
                               max_nfev=100)
        error = residual(result.x)
        if np.linalg.norm(error[:3]) < .0008 and np.linalg.norm(error[3:]) < .005:
            yield result.x
