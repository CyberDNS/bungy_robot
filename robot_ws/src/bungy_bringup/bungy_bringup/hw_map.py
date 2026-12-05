"""Loads config/hw_map.yaml (bumper GPIOs, ToF mux channels and offsets per position)."""
import os

import yaml
from ament_index_python.packages import get_package_share_directory

POSITIONS = ['front-left', 'front-right', 'rear-left', 'rear-right']


def topic_name(pos):
    return pos.replace('-', '_')  # front-left -> front_left


def load(path=''):
    if not path:
        path = os.path.join(get_package_share_directory('bungy_bringup'), 'config', 'hw_map.yaml')
    with open(path) as f:
        return yaml.safe_load(f)
