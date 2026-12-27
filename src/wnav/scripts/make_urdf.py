#!/usr/bin/env python3
"""Writes urdf/qbot.urdf (primitive shapes, dimensions from Quanser's URDF/repo)."""
import os


def inertial(m, ix, iy, iz):
    return (f'<inertial><mass value="{m}"/><inertia ixx="{ix}" iyy="{iy}" izz="{iz}" '
            'ixy="0" ixz="0" iyz="0"/></inertial>')


def link(name, geom='', xyz='0 0 0', rpy='0 0 0', mass=None, color=None, collide=True):
    body = ''
    if geom:
        o = f'<origin xyz="{xyz}" rpy="{rpy}"/><geometry>{geom}</geometry>'
        mat = f'<material name="{name}_m"><color rgba="{color or "0.2 0.2 0.2 1"}"/></material>'
        body = f'<visual>{o}{mat}</visual>' + (f'<collision>{o}</collision>' if collide else '')
    return f'  <link name="{name}">{body}{inertial(*mass) if mass else ""}</link>\n'


def joint(child, xyz, parent='base_link', kind='fixed'):
    axis = '<axis xyz="0 1 0"/>' if kind == 'continuous' else ''
    return (f'  <joint name="{child}_joint" type="{kind}"><parent link="{parent}"/>'
            f'<child link="{child}"/><origin xyz="{xyz}"/>{axis}</joint>\n')


def sensor(ref, inner):
    return f'  <gazebo reference="{ref}">{inner}</gazebo>\n'


out = '<?xml version="1.0"?>\n<robot name="qbot">\n' + link('base_footprint')
out += link('base_link', '<cylinder radius="0.285" length="0.13"/>', '0 0 0.015',
            mass=(16, 0.35, 0.35, 0.65))
out += joint('base_link', '0 0 0.112', 'base_footprint')
for side, y in (('left', 0.1964), ('right', -0.1964)):
    w = f'{side}_wheel'
    out += link(w, '<cylinder radius="0.04445" length="0.025"/>', rpy='1.5708 0 0',
                mass=(0.4, 0.00022, 0.0004, 0.00022), color='0.8 0 0 1')
    out += joint(w, f'0 {y} -0.06755', kind='continuous')
    out += sensor(w, '<mu1>1.2</mu1><mu2>1.2</mu2>')
for i, (x, y) in enumerate([(.15, .13), (.15, -.13), (-.15, .13), (-.15, -.13)]):
    c = f'caster{i}'
    out += link(c, '<sphere radius="0.0435"/>', mass=(0.05, 4e-5, 4e-5, 4e-5))
    out += joint(c, f'{x} {y} -0.06755')
    out += sensor(c, '<mu1>0.0</mu1><mu2>0.0</mu2>')
for name, xyz in (('lidar_link', '0.15 0 0.2'), ('imu_link', '0 0 -0.04'),
                  ('camera_link', '0.261 0 0.03')):
    out += link(name, '<box size="0.03 0.03 0.03"/>', mass=(0.01, 1e-6, 1e-6, 1e-6),
                collide=False)
    out += joint(name, xyz)

out += sensor('lidar_link', '''<sensor name="lidar" type="gpu_lidar"><always_on>true</always_on>
    <update_rate>10</update_rate><topic>scan</topic><gz_frame_id>lidar_link</gz_frame_id>
    <lidar><scan><horizontal><samples>360</samples><min_angle>-3.14159</min_angle>
    <max_angle>3.14159</max_angle></horizontal></scan>
    <range><min>0.12</min><max>10</max></range>
    <noise><type>gaussian</type><stddev>0.02</stddev></noise></lidar></sensor>''')
out += sensor('imu_link', '''<sensor name="imu" type="imu"><always_on>true</always_on>
    <update_rate>50</update_rate><topic>imu</topic><gz_frame_id>imu_link</gz_frame_id></sensor>''')
out += sensor('camera_link', '''<sensor name="cam" type="camera"><always_on>true</always_on>
    <update_rate>10</update_rate><topic>camera/image_raw</topic><gz_frame_id>camera_link</gz_frame_id>
    <camera><horizontal_fov>1.21</horizontal_fov><image><width>320</width><height>240</height></image>
    </camera></sensor>''')
out += '''  <gazebo>
    <plugin filename="gz-sim-diff-drive-system" name="gz::sim::systems::DiffDrive">
      <left_joint>left_wheel_joint</left_joint><right_joint>right_wheel_joint</right_joint>
      <wheel_separation>0.3928</wheel_separation><wheel_radius>0.04445</wheel_radius>
      <max_linear_acceleration>1.0</max_linear_acceleration>
      <min_linear_acceleration>-1.0</min_linear_acceleration>
      <topic>cmd_vel</topic><odom_topic>odom</odom_topic><tf_topic>tf</tf_topic>
      <frame_id>odom</frame_id><child_frame_id>base_footprint</child_frame_id>
      <odom_publish_frequency>30</odom_publish_frequency>
    </plugin>
    <plugin filename="gz-sim-joint-state-publisher-system"
            name="gz::sim::systems::JointStatePublisher"><topic>joint_states</topic></plugin>
  </gazebo>
</robot>
'''
root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
open(os.path.join(root, 'urdf/qbot.urdf'), 'w').write(out)
