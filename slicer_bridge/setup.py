import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'slicer_bridge'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    scripts=['scripts/fake_slicer_client.py', 'scripts/link_slicer_drb.sh'],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='dian',
    maintainer_email='faaiqmastyaga@gmail.com',
    description='TCP/JSON link to IntraopPlanner: planned screws in, align status out.',
    license='TODO: License declaration',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'bridge_node = slicer_bridge.bridge_node:main',
        ],
    },
)
