from setuptools import setup

setup(
    name='mini', version='0.1.0', license='MIT', packages=['mini'],
    package_data={'mini': ['course.json']},
    data_files=[('share/ament_index/resource_index/packages', ['resource/mini']),
                ('share/mini', ['package.xml']),
                ('share/mini/launch', ['launch/mini.launch.py'])],
    install_requires=['setuptools'], zip_safe=False,
    entry_points={'console_scripts': ['car = mini.car:main',
                                      'follower = mini.follower:main',
                                      'guard = mini.guard:main']},
)
