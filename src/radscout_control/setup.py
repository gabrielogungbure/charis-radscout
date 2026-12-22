from setuptools import setup, find_packages
package_name = 'radscout_control'
setup(
    name=package_name, version='0.1.0', packages=find_packages(exclude=['test']),
    data_files=[('share/ament_index/resource_index/packages', ['resource/' + package_name]),
                ('share/' + package_name, ['package.xml'])],
    install_requires=['setuptools'], zip_safe=True,
    maintainer='Gabriel Ogungbure', maintainer_email='radscout-maintainer@example.invalid',
    description='Analytic quadruped kinematics and conservative crawl gait', license='Proprietary',
    entry_points={'console_scripts': ['radscout_control_node = radscout_control.node:main', 'state_adapter = radscout_control.state_adapter:main']},
)
