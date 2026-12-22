from setuptools import find_packages, setup

package_name = 'guide_dog_core'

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
    maintainer='Li Wangwang',
    maintainer_email='2427789218@qq.com',
    description='Guidance, mode and obstacle-decision nodes.',
    license='MIT',
    entry_points={
        'console_scripts': [
            'guide_node = guide_dog_core.guide_node:main',
            'mode_node = guide_dog_core.mode_node:main',
            'decision_node = guide_dog_core.decision_node:main',
        ],
    },
)
