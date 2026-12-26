"""Simulation, SLAM Toolbox and visualization. No static map or AMCL."""
from grup12_final.launching import make_launch


def generate_launch_description():
    return make_launch('mapping')
