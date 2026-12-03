from glob import glob

from setuptools import setup

package_name = 'amr_fleet_adapter'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='amr_fleet',
    maintainer_email='user@example.com',
    description='Open-RMF fleet adapter (EasyFullControl) for the iw_hub fleet on Nav2',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'fleet_adapter = amr_fleet_adapter.fleet_adapter:main',
        ],
    },
)
