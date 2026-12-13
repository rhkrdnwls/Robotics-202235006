from glob import glob

from setuptools import find_packages, setup

package_name = 'final_project'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/urdf', glob('urdf/*.urdf')),
        # worlds/ 는 보관용이라 설치하지 않는다 (Gazebo 실행은 9_navigation 사용)
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='kwak',
    maintainer_email='1021woojin@gmail.com',
    description='Final project: Nav2 autonomous navigation for simulation and PCB robot',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'odom_dynamic_tf = final_project.odom_dynamic_tf:main',
        ],
    },
)
