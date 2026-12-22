from setuptools import setup, find_packages
package_name = 'radscout_safety'
setup(
    name=package_name, version='0.1.0', packages=find_packages(exclude=['test']),
    data_files=[('share/ament_index/resource_index/packages', ['resource/' + package_name]),
                ('share/' + package_name, ['package.xml'])],
    install_requires=['setuptools'], zip_safe=True,
    maintainer='Gabriel Ogungbure', maintainer_email='radscout-maintainer@example.invalid',
    description='Simulation command arbitration and model-level supervisory interlocks', license='Proprietary',
    entry_points={'console_scripts': ['radscout_safety_node = radscout_safety.node:main']},
)
