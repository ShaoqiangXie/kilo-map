from glob import glob

from setuptools import find_packages, setup


package_name = 'height_sensor_driver'
setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Maintainer',
    maintainer_email='maintainer@example.com',
    description='ASCII serial pressure and height sensor driver for ROS 2',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={'console_scripts': [
        'height_sensor_node = height_sensor_driver.node:main',
    ]},
)
