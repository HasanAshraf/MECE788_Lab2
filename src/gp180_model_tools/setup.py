from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'gp180_model_tools'

setup(
    name=package_name,
    version='2.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Student',
    maintainer_email='student@ualberta.ca',
    description='Lab 2: tools to inspect the GP180 model, its frames, its kinematics and its controllers.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'pose_player = gp180_model_tools.pose_player:main',
            'tf_inspector = gp180_model_tools.tf_inspector:main',
            'fk_from_urdf = gp180_model_tools.fk_from_urdf:main',
            'controller_check = gp180_model_tools.controller_check:main',
        ],
    },
)
