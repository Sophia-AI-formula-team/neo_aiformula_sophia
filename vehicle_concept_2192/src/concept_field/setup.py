from glob import glob
from setuptools import find_packages,setup
p='concept_field'
setup(name=p,version='2.7.7',packages=find_packages(),package_data={p:['*.json','*.npz','*.h','*.c']},
      data_files=[('share/ament_index/resource_index/packages',['resource/'+p]),
                  ('share/'+p,['package.xml']),('share/'+p+'/config',glob('config/*')),
                  ('share/'+p+'/launch',glob('launch/*.launch.py'))],
      install_requires=['setuptools'],zip_safe=False,
      maintainer='Sophia AI Formula',maintainer_email='maintainers@example.invalid',
      description='Isolated low-speed field evaluation',license='AGPL-3.0-only',
      entry_points={'console_scripts':['field_sink=concept_field.replay_sink:main',
                                      'field_throttle=concept_field.throttle:main',
                                      'field_panel=concept_field.panel:main',
                                      'field_drive=concept_field.drive:main']})
