import os
from glob import glob
from setuptools import setup

package_name = 'asv_sim'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*.urdf')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*.sdf')),
        (os.path.join('share', package_name, 'models', 'asv_car'), glob('models/asv_car/*.sdf')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Feri Ana',
    maintainer_email='feri@example.com',
    description='ARC Gazebo simulation',
    license='MIT',
    entry_points={'console_scripts': [
        'vision_node = asv_sim.vision_node:main',
        'navigator = asv_sim.navigator:main',
        'odom_tf = asv_sim.odom_tf:main',
        'field_viz = asv_sim.field_viz:main',
    ]},
)
