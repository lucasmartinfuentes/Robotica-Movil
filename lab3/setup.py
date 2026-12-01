from glob import glob

from setuptools import find_packages, setup

package_name = 'lab3'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*')),
        ('share/' + package_name + '/config', glob('config/*')),
        ('share/' + package_name + '/maps', glob('maps/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='lucas',
    maintainer_email='lucasmartinfuentes23@gmail.com',
    description='Lab 2 IIC2685: control en lazo cerrado y comportamientos reactivos',
    license='TODO: License declaration',
    entry_points={
        'console_scripts': [
            'sensor_model = lab3.sensor_model:main',
            'explorer = lab3.explorer:main',
            'particle_filter = lab3.particle_filter:main',
            'explore_client = lab3.explore_client:main',
        ],
    },
)