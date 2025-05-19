from setuptools import find_packages, setup

package_name = 'ComputerVisionPython'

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
    description='ROS 2 node die beelden ontvangt en logt',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'image_listener = ComputerVisionPython.ComputerVisionPython:main',
        ],
    },
)
