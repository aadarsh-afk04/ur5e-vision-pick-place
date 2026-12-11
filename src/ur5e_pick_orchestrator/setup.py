from setuptools import find_packages, setup

package_name = 'ur5e_pick_orchestrator'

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
    maintainer='UR5e pick-place developer',
    maintainer_email='dev@example.com',
    description='PyTrees behaviour-tree orchestrator for UR5e shelf pick-and-place',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'orchestrator = ur5e_pick_orchestrator.orchestrator:main',
        ],
    },
)
