from setuptools import setup
from glob import glob
p='omni_return_sim'
setup(name=p,version='0.3.0',packages=[p],data_files=[('share/ament_index/resource_index/packages',['resource/'+p]),('share/'+p,['package.xml','README.md']),('share/'+p+'/launch',glob('launch/*')),('share/'+p+'/config',glob('config/*'))],install_requires=['setuptools'],zip_safe=True,maintainer='Maintainer',maintainer_email='maintainer@example.com',description='Two pillar return demo',license='Apache-2.0',entry_points={'console_scripts':['plant = omni_return_sim.plant:main','vision = omni_return_sim.vision:main','mission = omni_return_sim.mission:main']})
