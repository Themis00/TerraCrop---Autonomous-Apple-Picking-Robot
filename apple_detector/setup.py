from setuptools import setup, find_packages

package_name = 'apple_detector'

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
    maintainer='harm',
    maintainer_email='harmfrima8@gmail.com',
    description='Apple detection ROS2 package using OpenCV',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'apple_detector_node = apple_detector.apple_detector_node:main',  # Dit maakt de node uitvoerbaar via ros2 run
        ],
    },
)

