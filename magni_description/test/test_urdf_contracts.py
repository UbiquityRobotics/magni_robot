"""Automated URDF, inertia, extrinsics, ezmap contract, and Gazebo Harmonic SDF tests."""

import glob
import math
import os
import shutil
import subprocess
import tempfile
import xml.etree.ElementTree as ET

import pytest
import yaml
from ament_index_python.packages import get_package_share_directory

VARIANTS = ['gen_6_mini', 'gen_6_midi', 'gen_5_silver', 'gen_6_microtractor']
EXPECTED_ROBOT_NAMES = {
    'gen_6_mini': 'gen_6_mini',
    'gen_6_midi': 'gen_6_midi',
    'gen_6_microtractor': 'gen_6_microtractor',
    'gen_5_silver': 'magni',
}


def _desc_share() -> str:
    return get_package_share_directory('magni_description')


def _expand(variant: str, extra_args: list[str] | None = None) -> str:
    xacro_path = os.path.join(_desc_share(), 'urdf', 'robots', f'{variant}.urdf.xacro')
    cmd = ['xacro', xacro_path] + (extra_args or [])
    res = subprocess.run(cmd, capture_output=True, text=True)
    assert res.returncode == 0, f'xacro failed for {variant} ({extra_args}):\n{res.stderr}'
    return res.stdout


def _assert_valid_inertials(root: ET.Element, variant: str) -> None:
    for link in root.findall('link'):
        inertial = link.find('inertial')
        if inertial is None:
            continue
        lname = link.attrib['name']
        mass = float(inertial.find('mass').attrib['value'])
        assert mass > 0.0, f'{variant}/{lname}: non-positive mass {mass}'
        ine = inertial.find('inertia')
        ixx = float(ine.attrib['ixx'])
        iyy = float(ine.attrib['iyy'])
        izz = float(ine.attrib['izz'])
        assert ixx > 0.0 and iyy > 0.0 and izz > 0.0, f'{variant}/{lname}: non-positive inertia'
        tol = 1e-9
        assert ixx + iyy + tol >= izz, f'{variant}/{lname}: violates Ixx+Iyy>=Izz ({ixx},{iyy},{izz})'
        assert ixx + izz + tol >= iyy, f'{variant}/{lname}: violates Ixx+Izz>=Iyy ({ixx},{iyy},{izz})'
        assert iyy + izz + tol >= ixx, f'{variant}/{lname}: violates Iyy+Izz>=Ixx ({ixx},{iyy},{izz})'


def test_rviz_robot_description_uses_transient_local() -> None:
    rviz_path = os.path.join(_desc_share(), 'config', 'urdf.rviz')
    data = yaml.safe_load(open(rviz_path, 'r', encoding='utf-8'))
    displays = data['Visualization Manager']['Displays']
    robot_models = [d for d in displays if d.get('Class') == 'rviz_default_plugins/RobotModel']
    assert robot_models, f'No RobotModel display found in {rviz_path}'
    for rm in robot_models:
        assert rm['Description Topic']['Value'] == '/robot_description'
        assert rm['Description Topic']['Durability Policy'] == 'Transient Local'


@pytest.mark.parametrize('variant', VARIANTS)
@pytest.mark.parametrize('use_sim', ['false', 'true'])
def test_all_variants_expand_and_validate(variant: str, use_sim: str) -> None:
    xml_str = _expand(variant, [
        f'use_sim:={use_sim}',
        'sonars_installed:=true',
        'shell_installed:=false',
        'tower_installed:=false',
        'camera_installed:=true',
        'gps_installed:=none',
    ])

    assert 'libgazebo_ros_' not in xml_str, f'Legacy Gazebo Classic plugin leaked in {variant}'

    root = ET.fromstring(xml_str)
    assert root.attrib['name'] == EXPECTED_ROBOT_NAMES[variant]
    _assert_valid_inertials(root, variant)

    gazebo_tags = root.findall('.//gazebo')
    if use_sim == 'false':
        assert len(gazebo_tags) == 0, f'<gazebo> tags leaked into hardware URDF for {variant}'
        assert 'ubiquity_motor_ros2/MotorHardware' in xml_str
    else:
        assert len(gazebo_tags) > 0, f'Expected Gazebo Harmonic tags for {variant} use_sim=true'
        assert 'gz_ros2_control/GazeboSimSystem' in xml_str
        assert 'GazeboSimROS2ControlPlugin' in xml_str

    # Every collision shape must be an analytical primitive (no mesh collisions)
    for col in root.findall('.//collision'):
        assert col.find('.//mesh') is None, f'Mesh collision found in {variant}; use primitives only'

    # Every package://magni_description/ mesh URI must resolve on disk
    desc_share = _desc_share()
    for mesh in root.findall('.//mesh'):
        uri = mesh.attrib.get('filename', '')
        if uri.startswith('package://magni_description/'):
            rel = uri[len('package://magni_description/'):]
            assert os.path.isfile(os.path.join(desc_share, rel)), f'Missing mesh in {variant}: {uri}'

    # Validate kinematics tree via check_urdf when available
    if shutil.which('check_urdf'):
        with tempfile.NamedTemporaryFile('w', suffix='.urdf', delete=False) as f:
            f.write(xml_str)
            urdf_path = f.name
        try:
            chk = subprocess.run(['check_urdf', urdf_path], capture_output=True, text=True)
            assert chk.returncode == 0, f'check_urdf failed for {variant}:\n{chk.stdout}\n{chk.stderr}'
        finally:
            os.unlink(urdf_path)


def test_gen6_mini_ground_truth_and_extrinsics_overrides(tmp_path) -> None:
    # 1. Ground-truth defaults
    default_xml = _expand('gen_6_mini', ['use_sim:=false'])
    root = ET.fromstring(default_xml)
    joints = {j.attrib['name']: j for j in root.findall('joint')}
    links = {l.attrib['name'] for l in root.findall('link')}

    for expected_link in (
        'base_footprint', 'base_link', 'left_wheel', 'right_wheel',
        'caster', 'caster_support', 'laser',
        'camera_link', 'camera_optical_frame', 'raspicam_sensor',
    ):
        assert expected_link in links, f'Missing link {expected_link} in gen_6_mini'

    assert [float(v) for v in joints['laser_joint'].find('origin').attrib['xyz'].split()] == [0.0, 0.0, 0.1]
    assert [float(v) for v in joints['camera_link_joint'].find('origin').attrib['xyz'].split()] == [0.06, 0.0, 0.07]

    # Gen 6 REP-103 optical TF chain
    assert joints['camera_optical_joint'].find('parent').attrib['link'] == 'camera_link'
    assert joints['camera_optical_joint'].find('child').attrib['link'] == 'camera_optical_frame'
    assert joints['raspicam_sensor_bridge_joint'].find('parent').attrib['link'] == 'camera_optical_frame'
    assert joints['raspicam_sensor_bridge_joint'].find('child').attrib['link'] == 'raspicam_sensor'

    # 2. Custom calibrated YAML overrides (ezmap/robot_bringup contract)
    lidar_yaml = tmp_path / 'lidar_extrinsics.yaml'
    cam_yaml = tmp_path / 'camera_extrinsics.yaml'
    gps_yaml = tmp_path / 'gps_extrinsics.yaml'
    lidar_yaml.write_text('x: 0.04\ny: -0.01\nz: 0.125\nroll: 0.0\npitch: 0.0\nyaw: 3.14159\n')
    cam_yaml.write_text('x: 0.075\ny: 0.005\nz: 0.085\nroll: 0.0\npitch: -0.25\nyaw: 0.1\n')
    gps_yaml.write_text('x: -0.09\ny: 0.0\nz: 0.14\nroll: 0.0\npitch: 0.0\nyaw: 0.0\n')

    override_xml = _expand('gen_6_mini', [
        'use_sim:=false',
        f'lidar_extrinsics_file:={lidar_yaml}',
        f'camera_extrinsics_file:={cam_yaml}',
        f'gps_extrinsics_file:={gps_yaml}',
        'camera_installed:=true',
        'gps_installed:=ublox',
    ])
    oroot = ET.fromstring(override_xml)
    ojoints = {j.attrib['name']: j for j in oroot.findall('joint')}
    assert [float(v) for v in ojoints['laser_joint'].find('origin').attrib['xyz'].split()] == [0.04, -0.01, 0.125]
    assert [float(v) for v in ojoints['camera_link_joint'].find('origin').attrib['xyz'].split()] == [0.075, 0.005, 0.085]
    assert [float(v) for v in ojoints['gps_joint'].find('origin').attrib['xyz'].split()] == [-0.09, 0.0, 0.14]

    # 3. camera_installed:=false omits camera frames cleanly
    nocam_links = {l.attrib['name'] for l in ET.fromstring(_expand('gen_6_mini', ['camera_installed:=false'])).findall('link')}
    assert 'camera_link' not in nocam_links
    assert 'laser' in nocam_links


def test_all_stock_extrinsics_yamls_valid() -> None:
    yaml_files = sorted(glob.glob(os.path.join(_desc_share(), 'urdf', 'extrinsics', '*.yaml')))
    assert len(yaml_files) >= 10
    for path in yaml_files:
        data = yaml.safe_load(open(path, 'r', encoding='utf-8'))
        assert isinstance(data, dict), f'{path} did not parse to dict'
        for key in ('x', 'y', 'z', 'roll', 'pitch', 'yaw'):
            assert key in data, f'{path} missing key {key}'
            val = float(data[key])
            assert math.isfinite(val), f'{path} has non-finite {key}={val}'


@pytest.mark.parametrize('variant', VARIANTS)
def test_gazebo_harmonic_sdf_conversion(variant: str) -> None:
    if not shutil.which('gz'):
        pytest.skip('gz CLI not installed in test environment')

    desc_share = _desc_share()
    env = os.environ.copy()
    env['GZ_SIM_RESOURCE_PATH'] = os.path.dirname(desc_share) + ':' + desc_share
    xml_str = _expand(variant, ['use_sim:=true'])

    with tempfile.NamedTemporaryFile('w', suffix='.urdf', delete=False) as f:
        f.write(xml_str)
        urdf_path = f.name
    try:
        res = subprocess.run(['gz', 'sdf', '-p', urdf_path], capture_output=True, text=True, env=env)
        assert res.returncode == 0, f'gz sdf -p failed for {variant}:\n{res.stderr}'
        assert 'GazeboSimROS2ControlPlugin' in res.stdout
        assert 'gpu_lidar' in res.stdout

        if variant != 'gen_6_microtractor':
            sdf_root = ET.fromstring(res.stdout)
            caster_cols = [
                c for c in sdf_root.findall('.//collision')
                if 'caster' in c.attrib.get('name', '')
            ]
            assert caster_cols, f'Expected caster collision in SDF for {variant}'
            for col in caster_cols:
                assert float(col.findtext('surface/friction/ode/mu') or '1') == 0.0
                assert float(col.findtext('surface/friction/ode/mu2') or '1') == 0.0
    finally:
        os.unlink(urdf_path)
