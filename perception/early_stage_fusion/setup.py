from setuptools import find_packages, setup
import os 
package_name = 'early_stage_fusion'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
    ('share/ament_index/resource_index/packages',
        ['resource/' + package_name]),
    ('share/' + package_name, ['package.xml']),    
    (os.path.join('share', package_name), [os.path.join(package_name, 'segment_bounding_box_cones.pt')]),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='daniel',
    maintainer_email='danielmunicio360@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'dual_realsense = early_stage_fusion.dual_camera:main',
            'lidar_transform = early_stage_fusion.lidar_pointcloud_transform:main',
        ],
    },
)
