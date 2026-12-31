from glob import glob
from setuptools import setup

setup(name='warehouse_exploration', version='0.1.0', packages=['warehouse_exploration'],
      data_files=[('share/ament_index/resource_index/packages', ['resource/warehouse_exploration']),
                  ('share/warehouse_exploration', ['package.xml']),
                  *[('share/warehouse_exploration/'+d, glob(d+'/*')) for d in ('launch','config')]],
      install_requires=['setuptools'], zip_safe=True, license='MIT',
      maintainer='Portfolio maintainer', maintainer_email='maintainer@example.com',
      entry_points={'console_scripts': [
          'explore = warehouse_exploration.explorer:main',
          'evaluate = warehouse_exploration.evaluator:main',
          'campaign = warehouse_exploration.campaign:main',
          'analyze = warehouse_exploration.analysis:main']})
