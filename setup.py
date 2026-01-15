from setuptools import setup
import os
from glob import glob #used to find file that match the condition

package_name = 'test_robot'

setup(
    name=pakage_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*.xacro')),
    ],
    
   install_requires=['setuptools'],
   zip_safe=True,
   maintainer='Ibrahim Abdellatif',
   maintainer_email='ebrahimatrees43@gmail.com',
   description='Mobile robot package',
   license='MIT',
   tests_require=['pytest'],
   entry_points={
       'console_scripts':[
           'gps_to_xy_converter = test_robot.gps_to_xy_converter:main',
           'robot_navigator = test_robot.robot_navigator:main',
       ],
   },
   
)
