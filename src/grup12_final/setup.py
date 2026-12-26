from glob import glob
from setuptools import setup

name = 'grup12_final'
setup(
    name=name, version='1.0.0', packages=[name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + name]),
        ('share/' + name, ['package.xml']),
        *[('share/' + name + '/' + d, sorted(glob(d + '/*.*')))
          for d in ['launch', 'config', 'models', 'worlds', 'rviz', 'maps']],
    ],
    install_requires=['setuptools'], zip_safe=False,
    maintainer='BIMU4101 Group 12', maintainer_email='group12@example.invalid',
    description='SmartGuard mapping, localization and navigation in Gazebo.',
    license='All rights reserved',
    entry_points={'console_scripts': ['lab = grup12_final.lab:main']},
)
