from setuptools import find_packages, setup

package_name = 'quadruped_control'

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
    maintainer='nitye',
    maintainer_email='nitye@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
        'gazebo_control_publisher = quadruped_control.gazebo_control_publisher:main',
        'gazebo_loop_closure = quadruped_control.gazebo_loop_closure:main',
        'control_angles_publisher = quadruped_control.control_angles_publisher:main',
        'gazebo_joint_states_modifier = quadruped_control.gazebo_joint_states_modifier:main',
        'gui_to_gazebo_mod = quadruped_control.gui_to_gazebo_mod:main',
        'rviz_joint_state_closer = quadruped_control.rviz_joint_state_closer:main',
        'rviz_gait_controller = quadruped_control.rviz_gait_controller:main',
        'bezier_trot_publisher = quadruped_control.bezier_trot_publisher:main'
        ],
    },
)
