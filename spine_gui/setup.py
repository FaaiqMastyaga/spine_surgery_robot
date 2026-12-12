import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'spine_gui'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='dian',
    maintainer_email='faaiqmastyaga@gmail.com',
    description='Robot dashboard (server and Qt client) with the Slicer panel.',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'dashboard_server = spine_gui.dashboard_server:main',
            'dashboard_client = spine_gui.dashboard_client:main',
        ],
    },
)
