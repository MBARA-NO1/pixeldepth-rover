from glob import glob

from setuptools import find_packages, setup

package_name = 'phone_bridge'

setup(
    name=package_name,
    version='0.2.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='pixeldepth-rover',
    maintainer_email='noreply@example.com',
    description='Time sync and liveness for the phone (the phone publishes ROS 2 topics itself)',
    license='Proprietary',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'phone_bridge = phone_bridge.bridge_node:main',
            'dummy_phone = phone_bridge.dummy_phone:main',
        ],
    },
)
