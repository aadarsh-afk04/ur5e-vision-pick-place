from setuptools import find_packages, setup

package_name = 'ur5e_pick_motion'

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
    description='MoveIt2 client and planning-scene setup for UR5e shelf picking',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'scene_setup = ur5e_pick_motion.scene_setup:main',
            'phase1_demo = ur5e_pick_motion.phase1_demo:main',
            'phase2_demo = ur5e_pick_motion.phase2_demo:main',
            'goto_pose = ur5e_pick_motion.goto_pose:main',
        ],
    },
)
