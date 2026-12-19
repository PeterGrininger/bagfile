from glob import glob

from setuptools import find_packages, setup

package_name = 'exercise_3'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*')),
        ('share/' + package_name + '/rviz', glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Grininger, Kiss',
    maintainer_email='todo@todo.todo',
    description='ARS3IL Exercise 3 - mapping (Cartographer) and Monte Carlo localization (AMCL)',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'pose_logger = exercise_3.pose_logger_node:main',
            'particle_logger = exercise_3.particle_logger_node:main',
            'kidnapper = exercise_3.kidnapper_node:main',
            'tf_filter = exercise_3.tf_filter_node:main',
            'scan_fix = exercise_3.scan_fix_node:main',
        ],
    },
)
