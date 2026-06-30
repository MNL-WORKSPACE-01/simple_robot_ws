from setuptools import find_packages, setup

package_name = 'custom_teleop'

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
    maintainer='tesla',
    maintainer_email='tesla@todo.todo',
    description='Robust WASD teleop for the patrol robot',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'wasd_teleop = custom_teleop.teleop:main',
            'wasd_teleop_guard = custom_teleop.guard:main',
        ],
    },
)
