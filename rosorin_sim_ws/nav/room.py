"""Small closed room for a single robot's laser-SLAM and Nav2 check."""
from drive.model import model


def box(name, pose, size):
    shape = f'<geometry><box><size>{size}</size></box></geometry>'
    return f"""<model name="{name}"><static>true</static><pose>{pose} 0 0 0</pose>
    <link name="body"><collision name="collision">{shape}</collision>
    <visual name="visual">{shape}</visual></link></model>"""


def room(robot, use_ekf=False):
    return f"""<sdf version="1.6"><world name="rosorin_room">
    <physics name="ode" type="ode"><max_step_size>0.001</max_step_size><real_time_update_rate>250</real_time_update_rate></physics>
    {box('floor', '0 0 -0.05', '6 5 0.1')}
    {box('east', '2.8 0 0.3', '0.1 4.5 0.6')}
    {box('west', '-2.8 0 0.3', '0.1 4.5 0.6')}
    {box('north', '0 2.2 0.3', '5.6 0.1 0.6')}
    {box('south', '0 -2.2 0.3', '5.6 0.1 0.6')}
    {box('pillar', '0.9 0.8 0.3', '0.45 0.35 0.6')}
    {model(robot, use_ekf=use_ekf)}
    </world></sdf>"""
