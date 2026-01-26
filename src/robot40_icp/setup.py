from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'robot40_icp'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), 
            glob(os.path.join('launch', '*.launch.py'))),
        (os.path.join('share', package_name, 'templates'), 
            glob(os.path.join('templates', '*.npy'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='root',
    maintainer_email='bartlomiej.hryniewski@gmail.com',
    description='ICP-based 2D pose estimation for robot40 objects',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'icp_node = robot40_icp.icp_node:main'
        ],
    },
)