from setuptools import setup

package_name = 'csi_camera'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='root',
    maintainer_email='root@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'simple_camera = csi_camera.ros2_simple_camera:main',
            'dual_camera = csi_camera.ros2_dual_camera:main',
            'back_camera_viz = csi_camera.back_camera_visualization:main'
        ],
    },
)
