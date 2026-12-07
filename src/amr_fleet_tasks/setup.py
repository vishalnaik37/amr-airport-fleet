from glob import glob

from setuptools import setup

package_name = 'amr_fleet_tasks'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/scenarios', glob('scenarios/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='amr_fleet',
    maintainer_email='user@example.com',
    description='Bag-run task requests (departures and arrivals) for the iw_hub fleet on Open-RMF',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'dispatch_bag_run = amr_fleet_tasks.dispatch_bag_run:main',
            'flight_scheduler = amr_fleet_tasks.flight_scheduler:main',
            'fleet_monitor = amr_fleet_tasks.fleet_monitor:main',
            'scenario_runner = amr_fleet_tasks.scenario_runner:main',
            'scenario_check = amr_fleet_tasks.scenario_check:main',
        ],
    },
)
