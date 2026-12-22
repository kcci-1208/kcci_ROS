from glob import glob

from setuptools import find_packages, setup

package_name = 'stella_safety'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='CJW',
    maintainer_email='noreply@users.noreply.github.com',
    description='STELLA N2 로봇 안전 노드',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'safety_node = stella_safety.safety_node:main',
            'scan_relay = stella_safety.scan_relay:main',
            'lidar_watchdog = stella_safety.lidar_watchdog:main',
        ],
    },
)
