from setuptools import find_packages, setup

package_name = 'fpv_course'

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
    maintainer='Anna Abramiak',
    maintainer_email='152866337+AbramiakA@users.noreply.github.com',
    description='Autonomous UAV navigation in simulation',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'flight_test = fpv_course.main:main',
        ],
    },
)
