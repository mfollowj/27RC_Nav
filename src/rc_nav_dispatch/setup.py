from setuptools import setup

package_name = 'rc_nav_dispatch'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', ['config/nav_dispatch.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='SCU27RC_Nav',
    maintainer_email='rc@example.com',
    description='Nav2 planner-only -> 位置点序列 -> mcu_bridge',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'nav_goal_dispatch = rc_nav_dispatch.nav_goal_dispatch:main',
        ],
    },
)
