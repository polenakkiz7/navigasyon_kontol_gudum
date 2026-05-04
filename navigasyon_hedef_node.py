import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64
import math # Mesafe ve açı hesapları için gerekli

class KoordinatTakipNode(Node):
    def __init__(self):
        super().__init__('koordinat_denetleyici')
        
        # --- HEDEF KOORDİNATLAR ---
        self.hedef_x = 10.0  # Gitmek istediğimiz X noktası (metre)
        self.hedef_y = 5.0   # Gitmek istediğimiz Y noktası (metre)
        
        # Mevcut Konum (Başlangıçta 0,0 varsayıyoruz)
        self.mevcut_x = 0.0
        self.mevcut_y = 0.0
        
        # --- ROS 2 HABERLEŞME ---
        # Konum bilgisini (X ve Y) dinliyoruz
        self.konum_abonesi_x = self.create_subscription(Float64, 'mevcut_x', self.konum_guncelle_x, 10)
        self.konum_abonesi_y = self.create_subscription(Float64, 'mevcut_y', self.konum_guncelle_y, 10)
        
        # İleri gitme gücünü yayınlıyoruz
        self.ileri_yayincisi = self.create_publisher(Float64, 'ileri_gucu', 10)
        
        # Her 0.1 saniyede bir mesafeyi kontrol et
        self.timer = self.create_timer(0.1, self.navigasyon_hesapla)
        
        self.get_logger().info('Koordinat Takip ve Hedef Navigasyon Sistemi Aktif!')

    def konum_guncelle_x(self, msg): self.mevcut_x = msg.data
    def konum_guncelle_y(self, msg): self.mevcut_y = msg.data

    def navigasyon_hesapla(self):
        # 1. Hedefe olan mesafeyi hesapla (Pisagor teoremi)
        mesafe = math.sqrt((self.hedef_x - self.mevcut_x)**2 + (self.hedef_y - self.mevcut_y)**2)
        
        # 2. Basit bir mantık: Eğer mesafe 0.5 metreden büyükse gitmeye devam et
        if mesafe > 0.5:
            ileri_komutu = 2.0  # Sabit bir hızla ilerle (Bunu PID'ye de bağlayabiliriz)
            self.get_logger().info(f'Hedefe Mesafe: {mesafe:.2f}m | İlerleniyor...')
        else:
            ileri_komutu = 0.0  # Hedefe varıldı, dur!
            self.get_logger().info('HEDEFE VARILDI! Araç sabitleniyor.')
            
        # 3. Komutu yayınla
        mesaj = Float64()
        mesaj.data = ileri_komutu
        self.ileri_yayincisi.publish(mesaj)

def main(args=None):
    rclpy.init(args=args)
    node = KoordinatTakipNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()