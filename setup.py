from setuptools import setup
package_name = 'xarm_perturbations'
setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='user',
    maintainer_email='user@todo.todo',
    description='xArm Lite6 trajectory and controller',
    license='MIT',
    entry_points={
        'console_scripts': [
            'name_writer = xarm_perturbations.name_writer:main',
            'circle_maker = xarm_perturbations.circle_maker:main',
            'position_controller = xarm_perturbations.position_controller:main',
            'perturbation_injector = xarm_perturbations.perturbation_injector:main',
        ],
    },
)
