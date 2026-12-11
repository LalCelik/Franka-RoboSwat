from setuptools import find_packages
from setuptools import setup

package_name = 'robo_sim'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/gazebo.launch.py']),
        ('share/' + package_name + '/launch', ['launch/gz_ctrl.launch.py']),
        ('share/' + package_name + '/launch', ['launch/swat_sim.launch.xml']),
        ('share/' + package_name + '/urdf', ['urdf/fer_gz.xacro']),
        ('share/' + package_name + '/config', ['config/fer_controllers.yaml']),
        ('share/' + package_name + '/config', ['config/sim.yaml']),
        ('share/' + package_name + '/worlds', ['worlds/swat.world.sdf']),
        ('share/' + package_name + '/models/ball', ['models/ball/model.sdf']),
    ],
    package_data={'': ['py.typed']},
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Jared Berry',
    maintainer_email='jarmibe7@gmail.com',
    description='A simple Franka simulation for testing robo_swat',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'ball_spawner = robo_sim.ball_spawner:main',
        ],
    },
)
