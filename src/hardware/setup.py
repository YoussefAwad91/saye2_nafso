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
    description='The ESP32 link, its stand-in for the laptop, and the camera',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'esp_link_node = hardware.esp_link_node:main',
            'fake_esp = hardware.fake_esp:main',
            'straight_test = hardware.straight_test:main',
            'camera_node = hardware.camera_node:main',
        ],
    },

)
