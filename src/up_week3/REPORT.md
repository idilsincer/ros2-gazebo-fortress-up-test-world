# Under Pressure AUV · Hafta 3 raporu

## Sistem ve araç

Tek launch, seçilen Gazebo Fortress dünyasını, aracı, ROS köprüsünü, durum
kestirimini, keşfi, 1. hafta heartbeat ve kamera izleme düğümlerini ve 2. hafta
hedef dedektörünü açar. Değerlendirme düğümü de varsayılan olarak başlatılır.
Aşağıdaki veri akışında gerçek konum yalnızca ölçüm ve RViz gösterimi için
kullanılır.

```text
Gazebo kamera ──► 1. ve 2. hafta düğümleri ──► /vision/* ─► maze_explorer
Gazebo lidar ────────────────────────────────────────────► maze_explorer
komuttan türetilen gürültülü hız ──┐                            │
Gazebo IMU ───────────────────────┴─► state_estimator ─────────┘
maze_explorer ──► /model/auv/cmd_vel ──► Gazebo VelocityControl
Gazebo gerçek odometri + temas ──► mission_evaluator ◄── ham/filtreli odometri
```

Aracın uzun ekseni ileri yön olan x eksenidir. 25 kg gövde için 0,21 m
yarıçaplı yatay kapsül görseli ve 0,85 × 0,424 × 0,48 m çarpışma kutusu
kullanıldı. İleri bakan kamera burundaki muhafazaya, lidar üst gövdeye
bitişiktir. IMU kapsülün içindedir. Gazebo ve RViz ortak görsel ölçüleri
kullanır.

Simülasyon düzlemseldir ve seyir yüksekliği 0,90 m'dir. Bu görevde seçilen
kinematik `VelocityControl` sistemi, komut ile gövde hızı arasındaki ilişkiyi
belirgin kılar ve keşif davranışını gözlemlemeyi kolaylaştırır. İtici kuvveti,
hidrodinamik sürükleme ve kaldırma kuvveti birlikte daha gerçekçi bir hız
tepkisi sağlardı. Bu seçenek, kalibrasyon gerektirdiği için uygulanmadı.

Kamera 640 × 480 çözünürlükte 10 Hz çalışır. Lidar, engel geometrisini ve
hedefe son yaklaşma mesafesini ölçer. IMU yönelim ve yaw hızını sağlar.
İtici komutundan türetilen DVL benzeri hız, hız ölçümünün gürültüsünü ve
sapmasını simüle eder. Temas sensörü değerlendirmede çarpışma olaylarını
sayar. Sabit derinlik için ek sensör gerekmedi. Sayısal gürültü değerleri ve
sürüş arayüzü [README](README.md) dosyasındadır.

## Kestirim, keşif ve kontrol

EKF durumu `[x, y, yaw, vx, vy, wz]` biçimindedir. Tahmin adımı gövde
hızlarını mevcut yönelimle odom düzlemine çevirir ve entegre eder. DVL, ileri
ve yanal hızları, IMU ise yaw ve yaw hızını düzeltir. Mutlak konum ölçümü
bulunmadığı için hız ölçeği sapması ve uzun seyirlerde biriken konum hatası
EKF çıktısında kalabilir. DVL kesilirse süreç modeli eldeki hızla çalışmaya
devam eder. Veri geri geldiğinde hız güncellemeleri yeniden başlar. Bir
tamamlayıcı filtre yaw'ı düzeltebilirdi. EKF, yatay hız ve konum
kovaryanslarını da yaydığı için seçildi.

Keşif, lidar ışınlarından oluşturulan doluluk ızgarasında ulaşılabilir
sınırları arar ve A* ile rota üretir. Uzaktan haritalanmış koridorlar da
kamera incelemesi için ziyaret edilebilir. Kestirilen konum engel etrafındaki
güvenlik payının içine düştüğünde rota ölçülmüş boş alandan çıkar.
Bu yaklaşım döngü ve çıkmazlarda önceki ziyaretleri kullanır. Hız sınırı
lidar noktalarına göre gövde kutusunun 0,45 saniye içindeki üç konumunu
denetler. Gerekirse hızı düşürür, durur veya boş alana doğru çekilir. Sadece duvar
takibi döngülerde aynı koridorları yeniden dolaşabilirdi. Doluluk haritası
kestirim kaymasına ve kısmi lidar görüşüne duyarlıdır. Gerçek duvar
geometrisine veya hedef koordinatına otonomi düğümlerinden erişilmez.

İkinci haftanın dedektörü kararlı aday sağladığında kontrolcü aynı karede
HSV saflığını doğrular. Kamera kutusu hedef yönünü ve yaklaşık mesafeyi
verir. Panelin yönündeki lidar ışınları ve kamera-lidar ötelemesi son yaklaşma
mesafesini iyileştirir. Ölçüm toleranslar içinde beş saniye kalırsa araç
durur ve `/mission/complete` yayımlanır. Hedef kaybında araç durarak geçerli
bir ölçüm bekler ve süre aşılırsa keşfe döner.

## Ölçümler

Ölçümler ve grafikler [benchmark klasöründe](docs/benchmark/) yer alır.
Koşu süresi ve hedefi merkezde tutma süresi simülasyon saatiyle ölçülür.
Temas sütunu ayrı temas olaylarını sayar. Son konum hatası için eşik,
gerçek kat edilen yolun %3'üdür.

| Lab. | Işık | Başlangıç (x, y, yaw) | Başarı | Süre (s) | Temas | Yol (m) | RMSE EKF (m) | RMSE ham (m) | Son konum (m) | Son yaw (rad) | Hedef (m) | Merkez |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| A | dim | -7.4, -0.3, 0.0 | Evet | 153.9 | 0 | 64.0 | 0.106 | 5.021 | 0.050 | 0.001 | 1.15 | 0.001 |
| A | dim | -7.6, 0.0, -0.3 | Evet | 157.5 | 0 | 65.2 | 0.097 | 4.600 | 0.099 | 0.000 | 1.16 | 0.008 |
| A | normal | -7.6, -0.3, 0.0 | Evet | 198.7 | 0 | 90.1 | 1.801 | 5.511 | 1.859 | 0.001 | 1.21 | 0.001 |
| A | normal | -7.6, 0.3, 0.3 | Hayır | — | 0 | 5.5 | 0.090 | 0.294 | 0.097 | 0.001 | 5.50 | — |
| B | dim | -7.4, -2.3, 0.0 | Evet | 153.0 | 0 | 65.4 | 0.153 | 5.673 | 0.212 | 0.000 | 1.22 | 0.003 |
| B | dim | -7.6, -2.0, -0.3 | Evet | 214.1 | 0 | 81.6 | 0.123 | 9.988 | 0.155 | 0.001 | 1.21 | 0.003 |
| B | normal | -7.6, -1.7, 0.3 | Evet | 243.4 | 0 | 108.3 | 0.142 | 11.081 | 0.163 | 0.001 | 1.17 | 0.002 |
| B | normal | -7.6, -2.3, 0.0 | Evet | 212.2 | 0 | 95.4 | 0.125 | 9.562 | 0.034 | 0.001 | 1.20 | 0.000 |

| Grup | Başarı | Temas | Ortalama EKF RMSE (m) | Ortalama ham RMSE (m) | Son hata < %3 |
|---|---|---|---|---|---|
| A / dim | 2/2 (%100) | 0 | 0.102 | 4.810 | 2/2 |
| A / normal | 1/2 (%50) | 0 | 0.945 | 2.902 | 2/2 |
| B / dim | 2/2 (%100) | 0 | 0.138 | 7.830 | 2/2 |
| B / normal | 2/2 (%100) | 0 | 0.133 | 10.321 | 2/2 |
| Toplam | 7/8 (%88) | 0 | 0.329 | 6.466 | 8/8 |

Görev 7/8 koşuda tamamlandı. Temas sensörü toplam 0 temas olayı kaydetti.

Ön denemede iki A koşusunda aynı dar dönüşte temas görüldü. Bunun ardından lidar tabanlı hız sınırı eklendi ve seri yeniden çalıştırıldı.

Labirent A’nın normal ışıkta (−7,6 m, +0,3 m, +0,3 rad) başlayan koşusunda planlayıcı ulaşılabilir sınır bulamadı. Araç yerinde taramaya devam etti ve 600 simülasyon saniyesinde görev zaman aşımına uğradı.

DVL verisi 5.00 simülasyon saniyesi kesildi. EKF konum hatası kesinti öncesinde 0.372 m, veri geri geldiğinde 1.823 m olarak ölçüldü. Kestirici kesintide uyarı verdi ve hız verisi döndüğünde ölçüm güncellemelerine devam etti.

Canlı parametre testinde yönelim kazancı 1,80’den 2,00’ye çıktı. Negatif kazanç reddedildi. [Terminal çıktısı](docs/evidence/canli_parametre.txt)

Örnek grafikler [gerçek yol, ham odometri ve EKF](docs/benchmark/a/mazea_normal_x-7.6_y-0.3_trajectory.png) ile [zamana bağlı konum hatası](docs/benchmark/a/mazea_normal_x-7.6_y-0.3_error.png) dosyalarındadır.

## Teslim

[Simülasyon görüntüleri ve demo akışı](docs/README.md) bölümünde iki genel
Gazebo görünümü, hedef tespiti ve RViz'deki kestirim ile gerçek iz bulunur.
Uçtan uca koşu videoları kaydedildi. PDF’deki 6–10 dakikalık aday anlatımı bu kayıtlara ayrıca eklenmelidir.
Kod katkısında kullanılan yapay zekâ desteği README'de belirtilmiştir.
