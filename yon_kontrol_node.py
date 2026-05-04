import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64

class YonKontrolNode(Node):
    def __init__(self):
        # Düğümü 'yon_denetleyici' ismiyle başlatıyoruz
        super().__init__('yon_denetleyici')
        
        # --- PID PARAMETRELERİ (Su Altı Dönüş Manevraları İçin) ---
        # Deniz suyunun direnci havadan fazladır, bu yüzden değerleri buna göre ayarladım.
        self.Kp_yon = 1.8  # Hedef açıdan uzaksak motorlara güç ver
        self.Ki_yon = 0.05 # Akıntı sürekli bir yöne döndürüyorsa gücü biriktir
        self.Kd_yon = 0.5  # Hedef açıya yaklaşınca savrulmayı önle (fren yap)
        
        # Değişkenler
        self.hedef_aci = 90.0  # Gitmek istediğimiz yön (Örn: 90.0 derece - Doğu)
        self.su_anki_aci = 0.0
        self.onceki_hata_yon = 0.0
        self.toplam_hata_yon = 0.0
        
        # --- ROS 2 HABERLEŞME ALTYAPISI ---
        
        # 1. Dinleyici (Subscriber): IMU/Pusula sensöründen gelen yönü dinle
        # Arkadaşının simülasyonda bu isimle (topic) veri göndermesi gerekir.
        self.imu_abonesi = self.create_subscription(
            Float64,
            'mevcut_yon',
            self.yon_dongusu,
            10)
            
        # 2. Yayıncı (Publisher): Sağ ve Sol motorları yönetecek komutu gönder
        # Bu komut aracın olduğu yerde veya giderken dönmesini sağlar.
        self.yon_yayincisi = self.create_publisher(Float64, 'donus_komutu', 10)
        
        self.get_logger().info('Yön Kontrol ve Dönüş Sistemi (Jazzy) Tam Kapasite Aktif!')

    def yon_dongusu(self, msg):
        """
        Sensörden her yeni yön verisi geldiğinde bu fonksiyon çalışır.
        """
        self.su_anki_aci = msg.data
        
        # 1. Hata Hesaplama (Hedef Açı - Şu anki Açı)
        hata_yon = self.hedef_aci - self.su_anki_aci
        
        # Açının -180 ile 180 derece arasında kalmasını sağlayan kontrol (Mantıksal Düzeltme)
        if hata_yon > 180: hata_yon -= 360
        if hata_yon < -180: hata_yon += 360
        
        # 2. PID Hesaplama (Güdüm ve Kontrol)
        # P (Oransal)
        P = self.Kp_yon * hata_yon
        
        # I (İntegral - Birikim)
        self.toplam_hata_yon += hata_yon
        I = self.Ki_yon * self.toplam_hata_yon
        
        # D (Türev - Frenleme)
        degisim = hata_yon - self.onceki_hata_yon
        D = self.Kd_yon * degisim
        
        # Toplam dönüş gücü
        donus_gucu = P + I + D
        
        self.onceki_hata_yon = hata_yon
        
        # 3. Komutu Yayınla
        mesaj = Float64()
        mesaj.data = donus_gucu
        self.yon_yayincisi.publish(mesaj)
        
        # Terminale bilgi yazdır (Takip için)
        self.get_logger().info(f'Hedef: {self.hedef_aci:.1f} | Mevcut: {self.su_anki_aci:.1f} | Güç: {donus_gucu:.2f}')

def main(args=None):
    rclpy.init(args=args)
    node = YonKontrolNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()