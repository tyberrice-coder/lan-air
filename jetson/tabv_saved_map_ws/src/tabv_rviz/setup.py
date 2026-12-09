from glob import glob
from setuptools import find_packages, setup

name = 'tabv_rviz'
data_files = [
    ('share/ament_index/resource_index/packages', ['resource/' + name]),
    ('share/' + name, ['package.xml']),
]
for directory in ('launch', 'rviz', 'urdf', 'meshes', 'maps', 'licenses'):
    data_files.append(('share/' + name + '/' + directory, glob(directory + '/*.*')))

setup(
    name=name,
    version='0.1.0',
    packages=find_packages(),
    data_files=data_files,
    install_requires=['setuptools'],
    tests_require=['pytest'],
    zip_safe=False,
    maintainer='Robot simulation team',
    maintainer_email='maintainer@example.invalid',
    description='Kinematic tracked aerial-ground robot demonstration for ROS 2 and RViz.',
    license='See licenses/NOTICE.txt',
    entry_points={'console_scripts': [
        'demo = tabv_rviz.demo_node:main',
        'predictive_demo = tabv_rviz.predictive_demo:main',
        'saved_map_planner = tabv_rviz.saved_map_node:main',
        'camera_demo = tabv_rviz.camera_demo:main',
        'sim_depth = tabv_rviz.sim_depth:main',
    ]},
)
