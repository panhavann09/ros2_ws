from setuptools import find_packages, setup

package_name = 'arm_control'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', ['config/robstride_motors.yaml']),
        ('share/' + package_name + '/launch', ['launch/arm_simulink.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='panha',
    maintainer_email='panha@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'joint_angles_subscriber = arm_control.joint_angles_subscriber:main',
            'joint_angles_publisher = arm_control.joint_angles_publisher:main',
            'robstride_can_driver = arm_control.robstride_can_driver:main',
            'simulink_bridge = arm_control.simulink_bridge_node:main',
            'joint_state_feedback = arm_control.joint_state_feedback_node:main',
        ],
    },
)
