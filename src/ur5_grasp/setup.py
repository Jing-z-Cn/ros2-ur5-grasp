from glob import glob
from setuptools import setup
setup(name='ur5_grasp', version='0.1.0', packages=['ur5_grasp'], tests_require=['pytest'], data_files=[('share/ament_index/resource_index/packages',['resource/ur5_grasp']),('share/ur5_grasp',['package.xml']),('share/ur5_grasp/config',glob('config/*')),('share/ur5_grasp/launch',glob('launch/*'))], entry_points={'console_scripts':['grasp = ur5_grasp.experiment:main']})
