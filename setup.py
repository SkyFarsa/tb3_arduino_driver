from setuptools import setup

package_name = 'tb3_arduino_driver'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/bringup.launch.py']),
        ('share/' + package_name + '/config', ['config/driver.yaml']),
    ],
    install_requires=['setuptools', 'pyserial'],
    zip_safe=True,
    maintainer='you',
    maintainer_email='you@example.com',
    description='Arduino Due motor driver replacement for TurtleBot3',
    license='MIT',
    entry_points={
        'console_scripts': [
            'driver = tb3_arduino_driver.driver:main',
        ],
    },
)
