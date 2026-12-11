from glob import glob
from setuptools import find_packages, setup

package_name = 'ur5e_pick_perception'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/models', glob('models/*.joblib') + glob('models/*.txt')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='UR5e pick-place developer',
    maintainer_email='dev@example.com',
    description='RGB-D perception: segmentation + trained classifier + 3D localisation of shelf items',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'collect_dataset = ur5e_pick_perception.collect_dataset:main',
            'train_classifier = ur5e_pick_perception.train_classifier:main',
            'item_locator = ur5e_pick_perception.item_locator:main',
        ],
    },
)
