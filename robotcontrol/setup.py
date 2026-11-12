from setuptools import find_packages
from setuptools import setup

package_name = 'robotcontrol'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', ['config/motion_planner.rviz']),
        ('share/' + package_name + '/config', ['config/motion_planner.yaml']),
        ('share/' + package_name + '/config', ['config/configurations.yaml']),
        ('share/' + package_name + '/config', ['config/planning_scene.yaml']),
        ('share/' + package_name + '/launch', ['launch/test.launch.py']),
        ('share/' + package_name + '/launch', ['launch/demo.launch.py']),
    ],
    package_data={'': ['py.typed']},
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='danishgalebotswe',
    maintainer_email='danishgalebotswe2026@u.northwestern.edu',
    description='Python interface for controlling a franka',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'pick = robotcontrol.pick:main',
            'mpi_tester = robotcontrol.test_node:main',
        ],
    },
)
