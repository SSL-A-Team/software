from setuptools import find_packages, setup

package_name = 'ateam_calibration'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='A-Team',
    maintainer_email='noreply@ateam.invalid',
    description='Bench and field calibration nodes.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'wheel_tuning_node = ateam_calibration.wheel_tuning_node:main',
        ],
    },
)
