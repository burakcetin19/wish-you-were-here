"""Araç durumu node'u: /dipper/durum. MAVROS verisini aracın diline çevirir.

  sub  /mavros/rc/out                   kanal 6 kanat katlama, 3 ve 7 motorlar
  sub  /mavros/global_position/rel_alt  yükseklik (suda negatif)
  pub  /dipper/derinlik                 std_msgs/Float64   m, su altında pozitif
  pub  /dipper/su_altinda               std_msgs/Bool
  pub  /dipper/kanat_katlama            std_msgs/Float64   0 açık, 1 katlı (komut)
  pub  /dipper/hava_motoru, su_motoru   std_msgs/Float64   0..1
"""
import rclpy
from mavros_msgs.msg import RCOut
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from std_msgs.msg import Bool, Float64


def su_altinda(derinlik, once, esik=0.3, histerezis=0.2):
    """Dalgada titremesin diye histerezisli: 0,3 m'de girer, 0,1 m'de çıkar."""
    return derinlik > (esik - histerezis if once else esik)


class Durum(Node):
    def __init__(self):
        super().__init__('durum')
        self.p_su = self.create_publisher(Bool, 'su_altinda', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.p_der = self.create_publisher(Float64, 'derinlik', 10)
        self.p_kanal = {i: self.create_publisher(Float64, ad, 10) for i, ad in ((5, 'kanat_katlama'), (2, 'hava_motoru'), (6, 'su_motoru'))}
        self.su = None
        self.create_subscription(RCOut, '/mavros/rc/out', self.kanallar, qos_profile_sensor_data)
        self.create_subscription(Float64, '/mavros/global_position/rel_alt', self.yukseklik, qos_profile_sensor_data)

    def kanallar(self, m):
        for i, p in self.p_kanal.items():
            if i < len(m.channels):
                p.publish(Float64(data=min(1.0, max(0.0, (m.channels[i] - 1000) / 1000.0))))

    def yukseklik(self, m):
        self.p_der.publish(Float64(data=-m.data))
        s = su_altinda(-m.data, bool(self.su))
        if s != self.su:
            self.su = s
            self.p_su.publish(Bool(data=s))


def main():
    rclpy.init()
    try:
        rclpy.spin(Durum())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()
