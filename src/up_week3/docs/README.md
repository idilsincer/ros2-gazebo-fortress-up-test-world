# Demo ve simülasyon görüntüleri

1. [Gazebo Labirent A genel görünümü](01_maze_a.png)
2. [Gazebo Labirent B genel görünümü](02_maze_b.png)
3. [Araç kamerasında hedef tespiti](03_detection.png)
4. [RViz ekranında kestirilen iz ve gerçek yol](04_rviz_path.png)
5. [Yatay kapsül ve sensör muhafazaları](05_auv.png)
6. [Kamera görüşündeki yakın kırmızı çeldirici](06_celdirici.png)

## 1. Genel görünümler (2 adet)

```bash
ros2 launch up_week3 week3.launch.py maze:=a lighting:=normal
# Gazebo penceresi açılınca üstten görünüme geçip ekran görüntüsü alın.
# Aynısını maze:=b ile tekrarlayın.
```

## 2. Kamera tespit debug görüntüsü

```bash
ros2 run rqt_image_view rqt_image_view /vision/debug_image
```

Hedef yaklaşırken debug görüntüsünde hedef kutusu, alan ve merkez
görülür. Kontrollü çeldirici koşusunda panel kamera görüntüsündeyken
dedektör `no detection` gösterdi ve keşif devam etti. Dedektör kırmızıya
yakın bir aday ürettiğinde keşif düğümünde ayrıca HSV saflık denetimi yapılır.

## 3. RViz: kestirilen iz + gerçek yol

Gerçek yolu da RViz'de göstermek için (yalnızca görselleştirme amaçlı,
kontrolcüye girdi değildir):

```bash
ros2 launch up_week3 week3.launch.py maze:=a record:=true
rviz2 -d $(ros2 pkg prefix up_week3)/share/up_week3/config/week3.rviz --ros-args -p use_sim_time:=true
```

RViz'de `Estimated path` (yeşil) `/explorer/path`, kamera paneli
`/vision/debug_image` hazır gelir. Turuncu `Ground truth` izi `/evaluation/path` üzerinden gelir.
`mission_evaluator` koşu sonunda `_trajectory.png` üretir; bu grafik "gerçek yol + ham + EKF"
üçlüsünü aynı üstten görünümde verir.

## 4. Sensör kesintisi gösterimi

```bash
# Ayrı terminal
ros2 param set /odom_source simulate_dropout true
# state_estimator çıktısında 2 s sonra:
#   [WARN] DVL (/sensors/dvl) silent for more than 2.0 s; ...
# 5 s sonra:
#   [INFO] DVL is back; velocity updates resumed.
```

## 5. Canlı parametre değişimi

```bash
ros2 param set /maze_explorer safety_distance 0.70   # kabul
ros2 param set /maze_explorer safety_distance -1     # reddedilir
ros2 param set /maze_explorer k_yaw 0.55              # kabul
ros2 param get /maze_explorer max_linear_speed
```

## 6. Loş aydınlatma

```bash
ros2 launch up_week3 week3.launch.py maze:=a lighting:=dim
```

## 7. Önceki haftalar

```bash
ros2 topic echo /up/heartbeat
ros2 topic hz /camera/image_raw      # ~10 Hz
ros2 topic echo /vision/target_detected
ros2 topic hz /vision/debug_image
```

## 8. Ölçüm koşuları

```bash
cd ~/ros2_ws && source install/setup.bash
src/up_week3/src/up_week3/tools/run_benchmark.sh
python3 src/up_week3/src/up_week3/tools/summarize_runs.py ~/up_week3_runs
```

Çıktıları README/REPORT içindeki sonuç tablosuna işleyin.

## 9. Kesintisiz koşu kaydı ve demo

- [Labirent A, normal ışık, uçtan uca kayıt](demo_a.mp4)
- [Labirent B, loş ışık, uçtan uca kayıt](demo_kosu.mp4)

Kamera, doluluk haritası ve iz kayıtları simülasyon saati sıfırdan başlar
ve yaklaşık 2× hızlandırılmıştır. Aday anlatımını içeren 6–10 dakikalık
teslim videosu bu kayıtlarla ve aşağıdaki akışla hazırlanabilir.

1. Labirent ve araç modeli tanıtımı; fizik seçimi ve alternatifler (1 dk).
2. Sensör seti ve gürültü/bias değerleri (1 dk).
3. EKF durum vektörü, ölçüm eşlemesi; ham odometri vs füzyon grafiği (1.5 dk).
4. Keşif algoritması ve zayıf noktaları (1.5 dk).
5. Görsel takip, renk doğrulama ve kontrolcü (1 dk).
6. Uçtan uca kesintisiz koşu (hızlandırılmış, 2 dk).
7. Ölçüm tablosu, hedef değerler, ulaşılamayanların nedenleri (1 dk).

## 10. Değerlendirme görüşmesi provası

- Labirentte bir duvarı/hedefi taşıyıp kod değişikliği olmadan çalıştırın.
- `safety_distance`, `k_yaw` veya `noise_std_vx` gibi bir değeri canlı değiştirin.
- `ros2 param set` geçersiz değerlerin reddedildiğini gösterin.
