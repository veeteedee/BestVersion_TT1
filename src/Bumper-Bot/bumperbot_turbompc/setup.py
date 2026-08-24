from setuptools import setup
import os
from glob import glob

package_name = 'bumperbot_turbompc'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'),
            glob('config/*.yaml')),
        (os.path.join('share', package_name, 'launch'),
            glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='bảo',
    maintainer_email='votandat2301@gmail.com',
    description='TurboMPC parallel controller for BumperBot',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'turbompc_node = bumperbot_turbompc.turbompc_node:main',
        ],
    },
)