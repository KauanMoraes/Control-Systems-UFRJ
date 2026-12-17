from setuptools import find_packages, setup

package_name = 'robot_pkg'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name, ['robot_pkg/robot.urdf']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='kauan_moraes',
    maintainer_email='kauancdmoraes1@gmail.com',
    description='TODO: Package description',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'robot_node = robot_pkg.robot:main',
            'traj_node = robot_pkg.trajectory:main'
        ],
    },
)
