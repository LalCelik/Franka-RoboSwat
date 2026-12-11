from setuptools import find_packages, setup

package_name = 'robo_swat'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/robo_sim.launch.py']),
        ('share/' + package_name + '/launch', ['launch/swatter.launch.py']),
        ('share/' + package_name + '/config', ['config/camera_link_params.yaml']),
        ('share/' + package_name + '/launch', ['launch/calibrator.launch.py']),
        ('share/' + package_name + '/config', ['config/planning_scene.yaml']),
        ('share/' + package_name + '/config', ['config/calibrator.yaml']),
        ('share/' + package_name + '/config', ['config/tags.yaml']),
        ('share/' + package_name + '/config', ['config/moveit.rviz']),
        ('share/' + package_name + '/config', ['config/servo.yaml']),

    ],
    package_data={'': ['py.typed']},
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='danishgalebotswe, jarmibe7, LalCelik, vankleyyi',
    maintainer_email='danishgalebotswe2026@u.northwestern.edu, jaredberry2026@u.northwestern.edu, zeynepcelikbilek2027@u.northwestern.edu, hsuan-huiyi2028@u.northwestern.edu',
    description='RoboSWAT: A ROS2 package for a robotic system that tracks and intercepts thrown objects using computer vision, fast path prediction, and motion planning.',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
        'calibration_tester = robo_swat.calibrator:main',
        'swatter = robo_swat.swat:main'
    ],
    },
)
