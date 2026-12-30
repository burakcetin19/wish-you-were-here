"""Bütün sistemi açar: Gazebo, ArduPlane SITL, MAVROS ve Dipper node'ları.

    ros2 launch dipper_ros dipper.launch.py                         3D pencere, tam görev
    ros2 launch dipper_ros dipper.launch.py video:=true             görevi videoya da kaydet
    ros2 launch dipper_ros dipper.launch.py gorev:=yok              yalnız sistemi aç, geçişleri action ile siz isteyin
    ros2 launch dipper_ros dipper.launch.py gazebo:=yok             Gazebo'suz, yalnız fizik
"""
import os
import time

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction, RegisterEventHandler, Shutdown
from launch.event_handlers import OnProcessExit, OnProcessIO
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

SECENEK = [
    ('gazebo', '3d', '3d | ekransiz | yok (yalnız fizik, kamera olmaz)'),
    ('gorev', 'tam', 'tam | kalkis | yok'),
    ('video', 'false', 'takip kamerasını kaydet ve yazılı kurgusunu yap; görev bitince kapanır'),
    ('kapat', 'false', 'görev bitince her şeyi kapat'),
    ('kamera', 'true', 'kameraları ROS 2 ye aktar'),
    ('gps_kes', 'true', 'su altında GPS olmasın (gerçekte olmaz)'),
    ('derinlik', '3.0', 'yüzme derinliği, m'),
    ('yuzme', '25.0', 'su altı yüzme süresi, s'),
    ('ruzgar', '0.0', 'ilk kalkış için rüzgârın geldiği yön, derece (0 = bilinmiyor)'),
    ('fcu_url', '', 'MAVROS bağlantısı; boşsa bu simülasyon'),
]


def repo_koku():
    """ros2/install/dipper_ros içinden repo kökü; başka yere kurduysanız DIPPER_KOK verin."""
    kok = os.environ.get('DIPPER_KOK') or os.path.realpath(os.path.join(get_package_prefix('dipper_ros'), '..', '..', '..'))
    if not os.path.isfile(os.path.join(kok, 'build', 'dipper_headless')):
        raise RuntimeError(f'{kok} içinde derlenmiş simülasyon yok. Önce ./scripts/kur.sh çalıştırın ya da DIPPER_KOK verin.')
    return kok


def kur(baglam):
    a = {ad: LaunchConfiguration(ad).perform(baglam) for ad, _, _ in SECENEK}
    evet = lambda ad: a[ad].lower() in ('true', '1', 'evet')  # noqa: E731
    kok, gz = repo_koku(), a['gazebo'] != 'yok'
    pay, mavros = get_package_share_directory('dipper_ros'), get_package_share_directory('mavros')
    saat = {'use_sim_time': gz}
    kayit = os.environ.get('DIPPER_KAYIT') or os.path.join(kok, 'kayit', time.strftime('%Y%m%d_%H%M%S'))
    fcu = a['fcu_url'] or f"tcp://127.0.0.1:{5760 + 10 * int(os.environ.get('DIPPER_SIRA', 0))}"

    komut = [os.path.join(kok, 'scripts', 'calistir.sh'), '--ros']
    komut += {'3d': [], 'ekransiz': ['--ekransiz'], 'yok': ['--hizli']}[a['gazebo']]
    komut += ['--video'] * (gz and evet('video')) + ['--gps-kes'] * evet('gps_kes')
    # Kapanışta video kurgusu yapılır; launch bu süre dolmadan zorla kapatmasın
    sim = ExecuteProcess(cmd=komut, output='screen', name='simulasyon', sigterm_timeout='120', sigkill_timeout='10',
                         additional_env={'DIPPER_KAYIT': kayit})

    mavros_node = Node(
        package='mavros', executable='mavros_node', namespace='mavros', output='log', arguments=['--ros-args', '--log-level', 'warn'],
        parameters=[os.path.join(mavros, 'launch', 'apm_config.yaml'), os.path.join(pay, 'config', 'mavros.yaml'),
                    {'fcu_url': fcu, 'gcs_url': '', 'tgt_system': 1, 'tgt_component': 1}])
    basladi = []

    def otopilot_hazir(olay):
        if 'ROS 2 bekleniyor' in olay.text.decode(errors='ignore') and not basladi:
            basladi.append(1)
            return [mavros_node]

    dugumler = [
        RegisterEventHandler(OnProcessIO(target_action=sim, on_stdout=otopilot_hazir)),
        RegisterEventHandler(OnProcessExit(target_action=sim, on_exit=[Shutdown(reason='simülasyon kapandı')])),
        sim,
        Node(package='dipper_ros', executable='gecis_kontrol', namespace='dipper', output='screen',
             parameters=[os.path.join(pay, 'config', 'gecis.yaml'), saat]),
        Node(package='dipper_ros', executable='durum', namespace='dipper', output='screen', parameters=[saat]),
    ]
    if gz:
        dosya = 'kopru.yaml' if evet('kamera') else 'kopru_saat.yaml'
        dugumler.append(Node(package='ros_gz_bridge', executable='parameter_bridge', name='kopru', namespace='dipper',
                             parameters=[{'config_file': os.path.join(pay, 'config', dosya)}]))
    if a['gorev'] != 'yok':
        gorev = Node(package='dipper_ros', executable='gorev', namespace='dipper', output='screen', parameters=[
            {'gorev': a['gorev'], 'derinlik': float(a['derinlik']), 'yuzme': float(a['yuzme']), 'ruzgar': float(a['ruzgar']),
             'kayit': kayit}, saat])
        son = Shutdown(reason='görev bitti') if evet('video') or evet('kapat') else \
            LogInfo(msg='Görev bitti. Simülasyon açık kalıyor; kapatmak için Ctrl+C.')
        dugumler += [gorev, RegisterEventHandler(OnProcessExit(target_action=gorev, on_exit=[son]))]
    return dugumler


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument(ad, default_value=v, description=d) for ad, v, d in SECENEK]
                             + [OpaqueFunction(function=kur)])
