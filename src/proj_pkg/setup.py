from setuptools import find_packages, setup

package_name = 'proj_pkg'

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
    maintainer='gatein',
    maintainer_email='gatein@todo.todo',
    description='TurtleBot ArUco-guided A* path planning and go-to-goal navigation package',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'calc=proj_pkg.calc:main',
            'A_star=proj_pkg.A_star:main',
            'go_to_goal=proj_pkg.go_to_goal:main',
            'esp32_robot=proj_pkg.esp32_robot:main',
        ],
    },
)
