from setuptools import find_packages, setup

package_name = 'pp_tracker'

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
    maintainer='ifeln',
    maintainer_email='ifeln@todo.todo',
    description='ROS 2 path tracking with Pure Pursuit and Stanley controllers.',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'path_publisher = pp_tracker.path_publisher:main',
            'pure_pursuit = pp_tracker.pure_pursuit:main',
            'stanley = pp_tracker.stanley:main'
        ],
    },
)

