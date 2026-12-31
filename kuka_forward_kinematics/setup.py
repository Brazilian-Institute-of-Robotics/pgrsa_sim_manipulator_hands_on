from setuptools import setup
import os
from glob import glob
package_name = 'kuka_forward_kinematics'
setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='user',
    maintainer_email='user@todo.todo',
    description='Forward kinematics of the KUKA KR70 R2100.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'fk_node    = kuka_forward_kinematics.fk_node:main',
            'fk_plotter     = kuka_forward_kinematics.fk_plotter:main',
            'fk_comparison  = kuka_forward_kinematics.fk_comparison:main',
        ],
    },
)
