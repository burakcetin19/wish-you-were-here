from glob import glob

from setuptools import setup

ad = 'dipper_ros'
setup(
    name=ad, version='0.1.0', packages=[ad],
    data_files=[('share/ament_index/resource_index/packages', ['resource/' + ad]),
                ('share/' + ad, ['package.xml']),
                ('share/' + ad + '/launch', glob('launch/*.launch.py')),
                ('share/' + ad + '/config', glob('config/*.yaml'))],
    install_requires=['setuptools'], zip_safe=True, license='MIT',
    maintainer='burakcetin19', maintainer_email='burakcetin19@users.noreply.github.com',
    description='Dipper hava-su aracının ROS 2 arayüzü',
    entry_points={'console_scripts': ['durum = dipper_ros.durum_node:main']},
)
