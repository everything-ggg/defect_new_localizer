from glob import glob
from setuptools import setup

package_name = 'defect_new_localizer'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/worlds', glob('worlds/*.world')),
        ('share/' + package_name + '/rviz', glob('rviz/*.rviz')),
        ('share/' + package_name + '/models/defect_cylinder',
            glob('models/defect_cylinder/*.sdf') + glob('models/defect_cylinder/*.config')),
        ('share/' + package_name + '/models/defect_cylinder/meshes',
            glob('models/defect_cylinder/meshes/*.stl')),
        ('share/' + package_name + '/models/camera_rig',
            glob('models/camera_rig/*.sdf') + glob('models/camera_rig/*.config')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ggg',
    maintainer_email='3090490586@qq.com',
    description='2D-to-3D defect localization on cylinder using Gazebo and ROS 2',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'defect_capture = defect_new_localizer.defect_capture:main',
            'two_view_locator = defect_new_localizer.two_view_locator:main',
        ],
    },
)
