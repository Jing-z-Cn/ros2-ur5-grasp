from glob import glob
from setuptools import setup

setup(name='ur5_lab', version='0.1.0', packages=['ur5_lab'],
      data_files=[('share/ament_index/resource_index/packages', ['resource/ur5_lab']),
                  ('share/ur5_lab', ['package.xml']),
                  ('share/ur5_lab/launch', glob('launch/*.launch.py')),
                  ('share/ur5_lab/config', glob('config/*'))],
      install_requires=['setuptools'], tests_require=['pytest'],
      entry_points={'console_scripts': ['experiment = ur5_lab.experiment:main']})
