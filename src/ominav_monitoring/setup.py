from setuptools import find_packages, setup

package_name = 'ominav_monitoring'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Sarath',
    maintainer_email='sarath@ominav.local',
    description='OmniNav performance monitoring and metrics logger',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'performance_monitor_node = ominav_monitoring.performance_monitor_node:main',
        ],
    },
)
