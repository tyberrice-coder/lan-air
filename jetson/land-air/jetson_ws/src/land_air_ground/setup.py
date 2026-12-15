from setuptools import setup

package = 'land_air_ground'
setup(
    name=package,
    version='0.1.0',
    packages=[package],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package]),
        ('share/' + package, ['package.xml']),
        ('share/' + package + '/config', ['config/ground.yaml', 'config/ground.rviz', 'config/mapless.rviz',
                                         'config/camera_ground.rviz']),
    ],
    maintainer='land-air',
    maintainer_email='maintainer@localhost.invalid',
    description='Mapless goal tracking and saved-map planning for a supervised ground vehicle',
    license='Proprietary',
    entry_points={'console_scripts': [
        'ground = land_air_ground.node:main',
        'camera_ground = land_air_ground.camera_ground:main',
        'inspect_map = land_air_ground.inspect_map:main',
        'operator_cli = land_air_ground.operator_cli:main',
    ]},
)
