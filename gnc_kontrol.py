import time

class NavigasyonSistemi:
    def __init__(self):
        # --- PID AYARLARI (Deniz Şartlarına Göre Kalibre Edildi) ---
        self.Kp = 2.5  # ORANSAL: Hata büyükse motorlara sert yüklenir.
        self.Ki = 0.5  # TOPLAMSAL: Akıntıyı ve tuzlu suyun kaldırma kuvvetini yenmek için güç biriktirir.
        self.Kd = 1.2  # TÜREVSEL: Su direncini hesaplar, sarsıntıyı önler ve hedefe yaklaşınca fren yapar.
        
        self.onceki_hata = 0
        self.toplam_hata = 0
        
    def kontrol_hesapla(self, hedef, mevcut_deger):
        """
        GNC (Güdüm, Navigasyon ve Kontrol) hesaplamasını yapan ana fonksiyon.
        """
        # 1. Adım: Hatanın Hesaplanması
        hata = hedef - mevcut_deger 
        
        # 2. Adım: P, I ve D bileşenlerinin hesaplanması
        P = self.Kp * hata
        self.toplam_hata += hata
        I = self.Ki * self.toplam_hata
        degisim = hata - self.onceki_hata
        D = self.Kd * degisim
        
        self.onceki_hata = hata
        
        # 3. Adım: Toplam motor komutunun üretilmesi
        return P + I + D

# --- GERÇEKÇİ DENİZ FİZİĞİ SİMÜLASYONU ---

beyin = NavigasyonSistemi()

# HEDEFLER VE BAŞLANGIÇ
hedef_derinlik = 10.0   # 10 metreye dalma görevi
mevcut_derinlik = 0.0   # Başlangıç noktası (Yüzey)
zaman_adimi = 0.5       # Her 0.5 saniyede bir hesaplama yapılır

# GERÇEK DENİZ VERİLERİ
yercekimi = 9.806       # m/s^2 (Dünya Standartı)
su_yogunlugu = 1025     # kg/m^3 (Tuzlu Deniz Suyu Yoğunluğu)
atmosfer_basinci = 101.325 # kPa (Yüzeydeki Hava Basıncı)

# DIŞ ETKENLER (Akıntı ve Kaldırma Kuvveti)
# Dikey Akıntı: Suyu sürekli yukarı iten 0.2 m/s hızında bir akıntı
akinti_etkisi = 0.2 

print(f"{'Zaman':<8} | {'Derinlik':<10} | {'Basınç (kPa)':<15} | {'Motor Gücü':<10}")
print("-" * 55)

for saniye in range(1, 21): # 10 saniyelik bir hareket izlemesi
    # 1. NAVİGASYON: Beyin mevcut veriye göre motor gücünü hesaplıyor
    guc = beyin.kontrol_hesapla(hedef_derinlik, mevcut_derinlik)
    
    # 2. GERÇEK BASINÇ HESABI: P = P_atm + (rho * g * h)
    # Su altına indikçe basınç fizik kurallarına göre doğrusal artar.
    hidrostatik_basinc = (su_yogunlugu * yercekimi * mevcut_derinlik) / 1000 
    toplam_basinc = atmosfer_basinci + hidrostatik_basinc
    
    # 3. HAREKET DENKLEMİ (Güdüm ve Kontrol Uygulaması)
    # Motor Gücü (+): Aşağı batırır | Akıntı/Kaldırma Kuvveti (-): Yukarı iter
    # Yoğun deniz suyunda batmak için motorun bu direnci yenmesi gerekir.
    mevcut_derinlik += (guc * 0.15) - (akinti_etkisi * 0.1)
    
    # Aracın fiziksel olarak su yüzeyinden dışarı fırlamasını engeller
    if mevcut_derinlik < 0: mevcut_derinlik = 0
    
    # Sonuçları ekrana yazdıralım
    print(f"{saniye*zaman_adimi:>6}s  | {mevcut_derinlik:>8.2f}m | {toplam_basinc:>12.2f}     | {guc:>10.2f}")
    time.sleep(zaman_adimi)