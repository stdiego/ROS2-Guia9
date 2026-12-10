from setuptools import setup

package_name = 'an5_bridge'

setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Curso AN5 - Universidad del Cauca',
    maintainer_email='curso.an5@example.org',
    description='Puente seguro AN5 sobre fr_ros2',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'puente = an5_bridge.puente_node:main',
        ],
    },
)
