from setuptools import find_packages, setup


setup(
    name='conveyor_nodes',
    version='1.0.0',
    packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/conveyor_nodes']),
        ('share/conveyor_nodes', ['package.xml']),
    ],
    install_requires=['setuptools'],
    maintainer='q133ss',
    maintainer_email='q133ss@users.noreply.github.com',
    description='Smart Conveyor perception, routing and statistics nodes.',
    license='MIT',
    entry_points={'console_scripts': [
        'perception = conveyor_nodes.perception:main',
        'controller = conveyor_nodes.controller:main',
        'statistics = conveyor_nodes.statistics:main',
    ]},
)
