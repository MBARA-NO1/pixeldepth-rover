from glob import glob

from setuptools import find_packages, setup

package_name = 'rover_localization'

setup(
    name=package_name,
    version='0.1.0',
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
    description='Self-localization from phone VIO, RTK GNSS and compasses; serial drivers for '
                'the ZED-F9P and the WitMotion compass',
    license='Proprietary',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'f9p_gnss = rover_localization.gnss_node:main',
            'witmotion_compass = rover_localization.compass_node:main',
            'localizer = rover_localization.localizer_node:main',
            'gnss_compass_localizer = rover_localization.gnss_compass_node:main',
            'monitor = rover_localization.monitor_node:main',
            'geo_mapper = rover_localization.geo_mapper_node:main',
        ],
    },
)
