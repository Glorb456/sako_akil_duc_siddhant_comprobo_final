from setuptools import find_packages, setup

package_name = 'lincoln_log_placer'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    # install the calibration files next to the scripts so vision_node can load them from its own folder
    package_data={package_name: ['calibration.npz', 'calibration_1080p.npz']},
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='siddhant',
    maintainer_email='glorb458@gmail.com',
    description='TODO: Package description',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'lincoln_log_orchestrator_node = lincoln_log_placer.lincoln_log_orchestrator_node:main',
            'apriltag_viewer = lincoln_log_placer.apriltag_viewer:main',
            'vision_node = lincoln_log_placer.vision_node:main',
        ],
    },
)
