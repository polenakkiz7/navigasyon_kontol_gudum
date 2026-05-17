import rclpy
from rclpy.node import Node
import math
import time

# Zeynep'in istediği standart ROS 2 mesaj tipleri
from std_msgs.msg import Float32, Int8, Empty
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Point, Twist

class AtlasNavigasyonSistemi(Node):
    def __init__(self):
        super().__init__('navigasyon_denetleyici')
        
        # =========================================================================
        # 👑 MANUEL AYAR MERKEZİ (Değerleri değiştirdiğinde kod kendi hesaplar)
        # =========================================================================
        self.arac_agirligi = 75.0   # kg Cinsinden (İstersen 10.0 yap, fizik buna göre döner)
        self.maks_hiz_limiti = 2.0  # m/s Cinsinden aracın gidebileceği üst limit
        self.su_yogunlugu = 1025.0  # kg/m^3 (Tuzlu Deniz Suyu Standartı)
        self.yercekimi = 9.806      # m/s^2
        
        # Hedef Tanımlamaları (Görev koordinatları)
        self.hedef_x = 10.0
        self.hedef_y = 5.0
        self.hedef_z = -3.0  # Dalınacak derinlik (eksi değer)

        # =========================================================================
        # 🛠️ GNC İÇ DURUM VE PID KALİBRASYONU (Ağırlığa göre ölçeklenir)
        # =========================================================================
        # Ağırlık azaldıkça sistemin aşırı tepki vermemesi için çarpan ekledik
        kutle_carpani = self.arac_agirligi / 75.0
        
        self.Kp_derinlik = 2.5 * kutle_carpani
        self.Kd_derinlik = 1.2 * kutle_carpani
        self.Kp_yon = 1.8
        
        # Anlık Konum Değişkenleri (Navigasyon Hafızası)
        self.mevcut_x = 0.0
        self.mevcut_y = 0.0
        self.mevcut_z = 0.0
        self.mevcut_yaw = 0.0
        self.son_gecerli_yaw = 0.0  # Çizgi kaybolduğunda kullanılacak (Dead Reckoning)
        
        self.onceki_derinlik_hatası = 0.0
        self.hedef_kilitli = False

        # =========================================================================
        # 📡 ZEYNEP'İN KONTRAT İSTEKLERİ (Yayıncılar ve Aboneler)
        # =========================================================================
        # 1. İstek: Odometri Verisi (/atlas/nav/odom)
        self.odom_yayincisi = self.create_publisher(Odometry, '/atlas/nav/odom', 10)
        
        # 2. İstek: Hedefe Kalan Mesafe (/atlas/nav/distance_to_target)
        self.mesafe_yayincisi = self.create_publisher(Float32, '/atlas/nav/distance_to_target', 10)
        
        # 3. İstek: Hedef Durumu (/atlas/nav/target_status)
        self.durum_yayincisi = self.create_publisher(Int8, '/atlas/nav/target_status', 10)
        
        # 5. İstek: Kalp Atışı (Heartbeat saniyede 1 kez)
        self.heartbeat_yayincisi = self.create_publisher(Empty, '/atlas/nav/heartbeat', 10)
        self.heartbeat_timer = self.create_timer(1.0, self.kalp_atisi_bas)
        
        # 4. İstek İçin Altyapı: Sema'nın (Görüntü İşleme) çizgi durumunu dinliyoruz
        # Çizgi varsa True, kaybolduysa False gelir.
        self.cizgi_abonesi = self.create_subscription(Int8, '/atlas/vision/line_status', self.cizgi_kontrol, 10)

        # Simülasyondan veya sensörlerden gelen ham verileri dinleyen ana döngü
        self.ana_dongu = self.create_timer(0.1, self.gnc_ana_islem)
        
        self.get_logger().info('Polen\'in GNC Sistemi Zeynep\'in Kontratına Uygun Şekilde Başlatıldı!')

    def cizgi_kontrol(self, msg):
        """ 4. GÖREV: Sema çizgiyi kaybetti mi kontrolü """
        if msg.data == 0:  # Çizgi kaybolduysa
            self.get_logger().warn('Sema çizgiyi kaybetti! Dead Reckoning (Tahmini Konum) devreye giriyor...')
            self.mevcut_yaw = self.son_gecerli_yaw # Robotu sapıttırmayıp son yönde tutuyoruz
        else:
            self.hedef_kilitli = True

    def kalp_atisi_bas(self):
        """ 5. GÖREV: Navigasyon Kalp Atışı """
        self.heartbeat_yayincisi.publish(Empty())

    def gnc_ana_islem(self):
        # 1. MESAFE VE TRİGONOMETRİ HESAPLARI (Yatay Düzlem)
        mesafe_x = self.hedef_x - self.mevcut_x
        mesafe_y = self.hedef_y - self.mevcut_y
        hedefe_kalan_mesafe = math.sqrt(mesafe_x**2 + mesafe_y**2)
        
        # 2. İSTEK: Hedefe kalan mesafeyi Zeynep'e gönderiyoruz
        mesafe_msg = Float32()
        mesafe_msg.data = float(hedefe_kalan_mesafe)
        self.mesafe_yayincisi.publish(mesafe_msg)
        
        # 3. İSTEK: Hedef Durumu Belirleme
        durum_msg = Int8()
        if hedefe_kalan_mesafe < 0.5:
            durum_msg.data = 2  # Hedefe ulaştı
        elif self.hedef_kilitli:
            durum_msg.data = 1  # Hedefe kilitlendi
        else:
            durum_msg.data = 0  # Arama yapıyor
        self.durum_yayincisi.publish(durum_msg)

        # 1. İSTEK: Odometri Verisini doldurup Zeynep'e basıyoruz
        odom_msg = Odometry()
        odom_msg.header.stamp = self.get_clock().now().to_msg()
        odom_msg.header.frame_id = 'odom'
        odom_msg.pose.pose.position.x = self.mevcut_x
        odom_msg.pose.pose.position.y = self.mevcut_y
        odom_msg.pose.pose.position.z = self.mevcut_z
        self.odom_yayincisi.publish(odom_msg)

        # GERÇEKÇİ FİZİKSEL BASINÇ VE DERINLIK MOTOR HESABI
        # Derinliğe bağlı su basıncı hesabı: P = rho * g * h
        anlik_basinc = (self.su_yogunlugu * self.yercekimi * abs(self.mevcut_z)) / 1000.0 # kPa
        
        # Basınç ve ağırlık faktörlü PID hesaplaması
        derinlik_hatasi = self.hedef_z - self.mevcut_z
        guc_z = (self.Kp_derinlik * derinlik_hatasi) + (self.Kd_derinlik * (derinlik_hatasi - self.onceki_derinlik_hatası))
        self.onceki_derinlik_hatası = derinlik_hatasi

        # Hız Sınırlandırması (Manuel girdiğimiz limit aşılmasın diye)
        if guc_z > self.maks_hiz_limiti: guc_z = self.maks_hiz_limiti

        # (Simülasyon entegrasyonu için yapay konum ilerletmesi)
        if hedefe_kalan_mesafe > 0.5:
            self.mevcut_x += 0.05
            self.mevcut_y += 0.02
        self.mevcut_z += (guc_z * 0.05)

def main(args=None):
    rclpy.init(args=args)
    node = AtlasNavigasyonSistemi()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
