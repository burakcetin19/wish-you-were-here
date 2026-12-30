from glob import glob

from setuptools import setup

ad = 'dipper_ros'
setup(
    name=ad, version='0.2.0', packages=[ad],
    data_files=[('share/ament_index/resource_index/packages', ['resource/' + ad]),
                ('share/' + ad, ['package.xml']),
                ('share/' + ad + '/launch', glob('launch/*.launch.py')),
                ('share/' + ad + '/config', glob('config/*.yaml'))],
    install_requires=['setuptools'], zip_safe=True, license='MIT',
    maintainer='burakcetin19', maintainer_email='burakcetin19@users.noreply.github.com',
    description='Dipper hava-su aracının ROS 2 kontrol, görev ve durum node\'ları',
    entry_points={'console_scripts': [
        'gecis_kontrol = dipper_ros.gecis_node:main',
        'gorev = dipper_ros.gorev_node:main',
        'durum = dipper_ros.durum_node:main',
    ]},
)
