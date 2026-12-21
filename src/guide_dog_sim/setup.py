from setuptools import find_packages, setup

package_name = 'guide_dog_sim'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Zhao Rui',
    maintainer_email='1963766466@qq.com',
    description='Kinematic base and virtual laser scanner.',
    license='MIT',
    entry_points={
        'console_scripts': [
            'base_node = guide_dog_sim.base_node:main',
            'radar_node = guide_dog_sim.radar_node:main',
        ],
    },
)
