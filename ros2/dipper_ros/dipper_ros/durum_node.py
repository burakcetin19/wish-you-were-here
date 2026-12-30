"""Dipper durum düğümü.

  sub  /mavros/statustext/recv          mavros_msgs/StatusText   Lua betiğinin evre mesajları
  sub  /mavros/rc/out                   mavros_msgs/RCOut        kanal 6 kanat katlama, 3 ve 7 motorlar
  sub  /mavros/global_position/rel_alt  std_msgs/Float64         yükseklik (suda negatif)
  cli  /mavros/set_stream_rate          mavros_msgs/StreamRate   ArduPilot'tan 10 Hz veri ister
  pub  /dipper/evre                     std_msgs/String          BATIR CIKIS DEVRIL UCUS DUSUS YUZ YUZER BITTI
  pub  /dipper/derinlik                 std_msgs/Float64         m, su altında pozitif
  pub  /dipper/su_altinda               std_msgs/Bool
  pub  /dipper/kanat_katlama            std_msgs/Float64         0 açık, 1 katlı (komut)
  pub  /dipper/hava_motoru, /dipper/su_motoru   std_msgs/Float64  0..1
"""
import rclpy
from mavros_msgs.msg import RCOut, StatusText
from mavros_msgs.srv import StreamRate
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from std_msgs.msg import Bool, Float64, String

from .durum import evre_bul, oran, su_altinda


class Durum(Node):
    def __init__(self):
        super().__init__('durum')
        son = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)  # geç bağlanan da son evreyi alır
        self.p_evre = self.create_publisher(String, 'evre', son)
        self.p_su = self.create_publisher(Bool, 'su_altinda', son)
        self.p_der = self.create_publisher(Float64, 'derinlik', 10)
        self.p_kanal = {5: self.create_publisher(Float64, 'kanat_katlama', 10),
                        2: self.create_publisher(Float64, 'hava_motoru', 10),
                        6: self.create_publisher(Float64, 'su_motoru', 10)}
        self.evre, self.su, self.veri_var = None, False, False
        self.create_subscription(StatusText, '/mavros/statustext/recv', self.metin, qos_profile_sensor_data)
        self.create_subscription(RCOut, '/mavros/rc/out', self.kanallar, qos_profile_sensor_data)
        self.create_subscription(Float64, '/mavros/global_position/rel_alt', self.yukseklik, qos_profile_sensor_data)
        self.hiz = self.create_client(StreamRate, '/mavros/set_stream_rate')
        self.create_timer(2.0, self.veri_iste)

    def veri_iste(self):
        if not self.veri_var and self.hiz.service_is_ready():
            self.hiz.call_async(StreamRate.Request(stream_id=0, message_rate=10, on_off=True))

    def metin(self, m):
        e = evre_bul(m.text)
        if e and e != self.evre:
            self.evre = e
            self.p_evre.publish(String(data=e))
            self.get_logger().info(f'evre {e}  ({m.text})')

    def kanallar(self, m):
        self.veri_var = True
        for i, p in self.p_kanal.items():
            if i < len(m.channels):
                p.publish(Float64(data=oran(m.channels[i])))

    def yukseklik(self, m):
        d = -m.data
        self.p_der.publish(Float64(data=d))
        s = su_altinda(d, self.su)
        if s != self.su:
            self.su = s
            self.p_su.publish(Bool(data=s))
            self.get_logger().info('su altında' if s else 'su üstünde')


def main():
    rclpy.init()
    n = Durum()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()
