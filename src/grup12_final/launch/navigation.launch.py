"""New simulation, saved map, AMCL and Nav2. No SLAM process."""
from grup12_final.launching import make_launch


def generate_launch_description():
    return make_launch('navigation')
