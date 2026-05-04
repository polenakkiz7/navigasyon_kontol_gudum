import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64
import time

class NavigasyonNode(Node):
    def __init__(self):
        super().__init__('navigasyon_denetleyici')
        
        # --- 1. GERÇEKÇİ DENİZ FİZİĞİ VE PID AYARLARI ---
        self.Kp = 2.5  # Oransal: Hedef uzaksa motorlara asıl
        self.Ki = 0.5  # İntegral: Akıntıyı ve tuzlu su direncini yen
        self.Kd = 1.2  # Türev: Sarsıntıyı önle ve fren yap
        
        # Fiziksel Sabitler (Tuzlu Deniz Suyu)
        self.su_yogunlugu = 1025.0  # kg/m^3
        self.yercekimi = 9.806      # m/s^2
        self.atmosfer_basinci = 101.325 # kPa
        
        # Değişkenler
        self.hedef_derinlik = 10.0   # 10 metreye inme görevi
        self.onceki_hata = 0.0
        self.toplam_hata = 0.0
        
        # --- 2. ROS 2 HABERLEŞME ALTYAPISI ---
        # Arkadaşının Gazebo/Simülasyondan göndereceği derinliği dinliyoruz
        self.derinlik_abonesi = self.create_subscription(
            Float64,
            'mevcut_derinlik',
            self.navigasyon_dongusu,
            10)
            
        # Hesapladığımız motor gücünü yayınlıyoruz
        self.motor_yayincisi = self.create_publisher(Float64, 'motor_komutu', 10)
        
        self.get_logger().info('Navigasyon ve Güdüm Sistemi Jazzy üzerinde aktif!')

    def navigasyon_dongusu(self, msg):
        """
        Bu fonksiyon her yeni sensör verisi geldiğinde otomatik çalışır.
        """
        mevcut_derinlik = msg.data
        
        # A. Gerçek Zamanlı Basınç Hesabı (Pascal Prensibi)
        hidrostatik_basinc = (self.su_yogunlugu * self.yercekimi * mevcut_derinlik) / 1000 
        toplam_basinc = self.atmosfer_basinci + hidrostatik_basinc
        
        # B. PID Hesaplama (Güdüm ve Kontrol)
        hata = self.hedef_derinlik - mevcut_derinlik
        self.toplam_hata += hata
        degisim = hata - self.onceki_hata
        
        # Motorlara gidecek ana güç komutu
        guc = (self.Kp * hata) + (self.Ki * self.toplam_hata) + (self.Kd * degisim)
        
        self.onceki_hata = hata
        
        # C. Komutu Yayınla
        komut_mesaji = Float64()
        komut_mesaji.data = guc
        self.motor_yayincisi.publish(komut_mesaji)
        
        # Terminale bilgi yazdır (Hata takibi için)
        self.get_logger().info(f'Derinlik: {mevcut_derinlik:.2f}m | Basınç: {toplam_basinc:.2f}kPa | Motor Gücü: {guc:.2f}')

def main(args=None):
    rclpy.init(args=args)
    node = NavigasyonNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()