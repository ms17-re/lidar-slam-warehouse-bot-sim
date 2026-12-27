from glob import glob
from setuptools import setup

setup(
    name='warehouse_benchmark', version='0.1.0',
    packages=['warehouse_benchmark'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/warehouse_benchmark']),
        ('share/warehouse_benchmark', ['package.xml']),
        *[('share/warehouse_benchmark/' + d, glob(d + '/*'))
          for d in ('launch', 'config', 'worlds')],
    ],
    install_requires=['setuptools'], zip_safe=True,
    maintainer='Portfolio maintainer', maintainer_email='maintainer@example.com',
    description='Warehouse integration and evaluation', license='MIT',
    entry_points={'console_scripts': [
        'mission = warehouse_benchmark.mission:main',
        'suite = warehouse_benchmark.suite:main',
        'analyze = warehouse_benchmark.analyze:main',
    ]},
)
