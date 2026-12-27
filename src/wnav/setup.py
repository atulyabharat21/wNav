from glob import glob
from setuptools import setup

share = 'share/wnav'
setup(
    name='wnav',
    version='0.1.0',
    packages=['wnav'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/wnav']),
        (share, ['package.xml']),
        (share + '/launch', glob('launch/*.py')),
        (share + '/config', glob('config/*.yaml')),
        (share + '/urdf', glob('urdf/*')),
        (share + '/worlds', glob('worlds/*.sdf')),
        (share + '/models', glob('models/*.npz')),
    ],
    install_requires=['setuptools'],
    entry_points={'console_scripts': [
        'bind_sensor = wnav.bind_sensor:main',
        'planner = wnav.planner_node:main',
        'navigator = wnav.navigator_node:main',
    ]},
)
