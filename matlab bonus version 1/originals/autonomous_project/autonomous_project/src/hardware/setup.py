from setuptools import find_packages, setup

package_name = 'hardware'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='root',
    maintainer_email='23P0245@eng.asu.edu.eg',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'motor_driver_node = hardware.motor_driver_node:main',
            'encoder_node = hardware.encoder_node:main',
            'imu_node = hardware.imu_node:main',
            'ultrasonic_node = hardware.ultrasonic_node:main',
            'camera_node = hardware.camera_node:main',
        ],
    },

)
