from glob import glob

from setuptools import find_packages, setup

package_name = 'ina260_battery_monitor'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/systemd', glob('systemd/*')),
        ('share/' + package_name + '/scripts', ['scripts/install-service.sh']),
    ],
    install_requires=['setuptools', 'pyyaml', 'smbus2'],
    zip_safe=True,
    maintainer='Aditya Kamath (Kamath Robotics)',
    maintainer_email='adityakamath@live.com',
    description='Measures an Adafruit INA260 current/power sensor continuously in a ROS-free service (software coulomb counting for charge and percentage) and publishes sensor_msgs/BatteryState from it.',
    license='Apache-2.0',
    extras_require={'test': ['pytest']},
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'battery_monitor_node = ina260_battery_monitor.battery_monitor_node:main',
            'battery_events_node = ina260_battery_monitor.battery_events_node:main',
            'battery_nodes = ina260_battery_monitor.battery_events_node:main_combined',
            'ina260_calibrate = ina260_battery_monitor.calibrate:main',
            'ina260_battery_service = ina260_battery_monitor.service:main',
            'ina260_battery_status = ina260_battery_monitor.status:main',
        ],
    },
)
