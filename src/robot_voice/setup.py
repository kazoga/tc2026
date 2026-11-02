from setuptools import setup
setup(name='robot_voice', version='0.1.0', packages=['robot_voice'],
      data_files=[('share/ament_index/resource_index/packages', ['resource/robot_voice']),
                  ('share/robot_voice', ['package.xml', 'README.md']),
                  ('share/robot_voice/docs', ['docs/robot_voice_詳細設計書.md']),
                  ('share/robot_voice/launch', ['launch/voice.launch.py'])],
      install_requires=['setuptools'], zip_safe=True,
      maintainer='nkb', maintainer_email='nakaba_tokutoku@hotmail.com',
      description='Optional offline Japanese robot status announcements', license='Apache-2.0',
      entry_points={'console_scripts': ['voice_node = robot_voice.voice_node:main',
                                       'prepare_voice_runtime = robot_voice.prepare_runtime:main']})
