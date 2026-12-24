from glob import glob

from setuptools import setup

package_name = 'rover_gnss'

setup(
    name=package_name,
    version='0.1.0',
    packages=[],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml') + glob('config/*.rules')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='pixeldepth-rover',
    maintainer_email='noreply@example.com',
    description='Launch files for the ZED-F9P (ublox_dgnss) and the NTRIP client',
    license='Proprietary',
    tests_require=['pytest'],
)
