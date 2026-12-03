# Under Pressure AUV — 3. Hafta (up_week3)

Hafta 3 ROS 2 paketi, EKF tabanlı durum kestiriciyi ve gürültülü sensör
setine sahip AUV modelini bir araya getirir. Sistem
bilinmeyen labirentte doluluk ızgarasıyla keşif yapar ve
`red_target_detector` ile görsel hedef takibi gerçekleştirir.

Gazebo koşularının sonuçları ve teslim durumunu [raporda](REPORT.md), ekran görüntülerini [docs klasöründe](docs/README.md) bulabilirsiniz.

## 1. Sürümler ve çalışma ortamı

| Bileşen | Sürüm |
|---|---|
| İşletim sistemi | Ubuntu 22.04 LTS |
| ROS 2 | Humble Hawksbill |
| Simülatör | Gazebo Fortress (Ignition Gazebo 6.18) |
| Python | 3.10 |
| OpenCV / NumPy | python3-opencv (4.x) / python3-numpy |
| `ros_ign_bridge`, `ros_ign_gazebo` | Humble sürümleri |
| `nav2`, `slam_toolbox`, `Cartographer` | **kullanılmadı** (ister gereği) |

## 2. Depo yapısı

ROS paketi `src/up_week3/` altında yer alır. Paket içinde `launch`, `config`,
`models`, `worlds`, `tools`, `test` ve Python düğümlerini içeren `up_week3`
klasörleri bulunur. Çalışma alanında `up_week1` ve `up_week2` ayrı ROS paketleri
olarak `up_week3` deposunun yanında yer alır.

## 3. Derleme ve çalıştırma

```bash
# Çalışma alanının src/ dizininde üç paket de bulunmalı
# src/up_week1, src/up_week2, src/up_week3/src/up_week3

# 2) Derleyin
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash

# 3) Simülasyonu başlatın
ros2 launch up_week3 week3.launch.py maze:=a lighting:=normal
```

Tek launch dosyası Gazebo dünyasını, aracı, köprüyü, 1./2. hafta düğümlerini,
`odom_source`, `state_estimator`, `maze_explorer` ve `mission_evaluator`
düğümlerini başlatır. Görev kullanıcı müdahalesi olmadan başlar.

### Launch argümanları

| Argüman | Değerler | Varsayılan | Açıklama |
|---|---|---|---|
| `maze` | `a`, `b` | `a` | `worlds/maze_a.sdf` / `maze_b.sdf` |
| `lighting` | `normal`, `dim` | `normal` | `_dim` dünya varyantı + dedektör eşikleri |
| `x`, `y`, `yaw` | float | labirent planındaki giriş | Aracın başlangıç konumu/yönü |
| `gui` | `true`,`false` | `true` | Gazebo istemcisi |
| `record` | `true`,`false` | `true` | Değerlendirme aracını çalıştır |
| `output_dir` | yol | `~/up_week3_runs` | Ölçüm dosyaları |
| `previous_package` | paket adı | `up_week2` | 2. hafta dedektörünün paketi |

Örnekler:

```bash
ros2 launch up_week3 week3.launch.py maze:=b lighting:=dim x:=-8.0 y:=-2.0 yaw:=0.2
ros2 launch up_week3 week3.launch.py maze:=a gui:=false record:=false
```

RViz (ayrı terminal, isteğe bağlı):

```bash
rviz2 -d $(ros2 pkg prefix up_week3)/share/up_week3/config/week3.rviz --ros-args -p use_sim_time:=true
```

## 4. Araç modeli ve hareket arayüzü

Model: `models/auv/model.sdf` (görsel + çarpışma + eylemsizlik) ve TF için
`models/auv.urdf`.

| Özellik | Değer |
|---|---|
| Gövde | ileri x eksenine paralel kapsül, yarıçap 0.21 m, gövde uzunluğu 0.82 m, gövde genişliği 0.42 m |
| Kütle | 25 kg |
| Eylemsizlik | ixx=0.51, iyy=izz=1.30 kg·m² |
| Çalışma yüksekliği | z = 0.90 m (sabit derinlik varsayımı) |
| Kamera | ön gövdeye bağlı, ileri bakış, 640×480, 10 Hz |

Kamera muhafazası burunla, lidar muhafazası üst gövdeyle kesişir. IMU gövdenin merkezindedir. Çarpışma kutusu 0.85 × 0.424 × 0.48 m boyutundadır.

**Sürüş yöntemi** nötr yüzdürme varsayımıyla dünya yerçekimi sıfırdır; araç
Gazebo `VelocityControl` sistemi ile kinematik hız kontrolü altındadır. Bu
yaklaşım, itici/hidrodinamik modelin getireceği kontrol gecikmesi ve temas
belirsizliklerini ortadan kaldırarak keşif ve füzyon davranışını
tekrarlanabilir kılar. Alternatif olarak itici kuvveti + sürtünme modeli
değerlendirilmiş, ancak 10 dakikalık görev süresi ve dar koridorlarda
tekrarlanabilirlik için kinematik kontrol seçilmiştir (ayrıntı: REPORT.md).

**Hareket komutu arayüzü**

| Konu | Tip | Birim | Anlam |
|---|---|---|---|
| `/model/auv/cmd_vel` | `geometry_msgs/msg/Twist` | m/s, rad/s | `linear.x`: ileri, `linear.y`: yanal (strafe), `angular.z`: yaw hızı |

Araç düzlemseldir; `linear.z`, `angular.x`, `angular.y` yok sayılır. Hız
sınırları `config/controller.yaml` içindedir.

## 5. Sensörler ve gürültü modelleri

| Sensör | Konu | Tip | Hız | Gürültü / sapma |
|---|---|---|---|---|
| Kamera | `/camera/image_raw` | `sensor_msgs/Image` | 10 Hz | Gauss, σ=0.008 (8-bit normalize) |
| IMU | `/sensors/imu` | `sensor_msgs/Imu` | 50 Hz | jiroskop σ=0.0015 rad/s; **yaw hızına sabit bias +0.0025 rad/s**; ivme σ=0.02 m/s² |
| Lidar (DVL yerine mesafe) | `/sensors/scan` | `sensor_msgs/LaserScan` | 10 Hz | Gauss, σ=0.012 m, 720 ışın, 0.16–15 m |
| DVL benzeri hız kaynağı | `/sensors/dvl` | `geometry_msgs/TwistStamped` | 30 Hz | σ_vx=0.025 m/s, σ_vy=0.020 m/s, σ_wz=0.010 rad/s; **hız ölçek sapması %1.5**, **yaw hızı bias +0.012 rad/s** |
| Temas | `/sensors/contact` | `ros_gz_interfaces/Contacts` | 30 Hz | — (yalnızca değerlendirme) |

Gürültü değerleri, gerçek su altı sensörlerinin tipik gürültü seviyeleri ve
labirent koridor genişliği (1.8 m) dikkate alınarak seçildi: lidar hatası
koridor genişliğinin ~%0.7'si, DVL hatası 1 s'de ~2.5 cm konum sapması
üretecek mertebede, yaw bias'ı ise 60 s'de ~0.7 rad'lık ham odometri kayması
yaratacak şekilde ayarlandı. Bias'lar ham odometrinin uzun vadede ayrışmasını,
filtrenin ise IMU yönelimiyle bunu düzeltmesini sağlar.

**Neden bu sensörler?** Kamera hedefi görmek, IMU yönelimi ve yaw hızını,
DVL ileri/yanal hızı, lidar engel geometrisini sağlar. Derinlik sensörü sabit
derinlik varsayımı nedeniyle eklenmedi; manyetometre kapalı ortamda
güvenilmez olduğu için kullanılmadı.

## 6. Durum kestirici (`state_estimator`)

Kendi yazdığımız 6 durumlu Genişletilmiş Kalman Filtresi (EKF).
Durum vektörü (gövde çerçevesi):

```
x = [x, y, yaw, vx, vy, wz]ᵀ
```

**Süreç modeli** (sabit gövde hızı, düzlemsel kinematik):

```
x'   = x + (vx cosψ − vy sinψ) Δt
y'   = y + (vx sinψ + vy cosψ) Δt
ψ'   = wrap(ψ + wz Δt)
vx', vy', wz' = vx, vy, wz          (Q ile rastgele yürüyüş)
```

**Ölçüm modelleri**

| Ölçüm | Konu | H | Düzelttiği durum | R |
|---|---|---|---|---|
| IMU yönelimi (yaw) | `/sensors/imu` | [0 0 1 0 0 0] | yaw | 0.0025 rad² |
| IMU jiroskop z | `/sensors/imu` | [0 0 0 0 0 1] | wz | 0.010 (rad/s)² |
| DVL vx | `/sensors/dvl` | [0 0 0 1 0 0] | vx | 0.010 (m/s)² |
| DVL vy | `/sensors/dvl` | [0 0 0 0 1 0] | vy | 0.010 (m/s)² |

Konum (x,y) doğrudan ölçülmez; hız entegrasyonu ile yayılır, DVL hızları ve
IMU yaw'ı bunu dolaylı olarak düzeltir. Açı yeniliği (innovation) wrap edilir.
IMU ivmesi sabit derinlik varsayımı nedeniyle filtrelenmez.

**Çıktılar**

| Konu | Tip | Hız | İçerik |
|---|---|---|---|
| `/odometry/filtered` | `nav_msgs/Odometry` | 30 Hz | pose + twist + dolu kovaryanslar |
| `odom → base_link` | TF | 30 Hz | EKF kestirimi |
| `/odometry/raw` | `nav_msgs/Odometry` | 30 Hz | Ham (bias'lı) ölü hesap |

`Q`, `R`, başlangıç kovaryansı ve `sensor_timeout` **`config/estimator.yaml`**
dosyasından ROS parametresi olarak yüklenir.

**Sensör kesintisi:** Bir ölçüm `sensor_timeout` (varsayılan 2.0 s) boyunca
gelmezse filtre o sensörü atlar, diğerleriyle devam eder ve terminale uyarı
yazar. Veri dönünce otomatik olarak yeniden kullanılır:

```bash
# DVL'yi 5 s sustur (değerlendirme senaryosu)
ros2 param set /odom_source simulate_dropout true
# veya IMU'yu yayıncı tarafında durdurup state_estimator loglarını izleyin
ros2 param set /state_estimator r_dvl_vx 0.5   # geçerli, canlı ayar
```

## 7. Labirentler

Labirentler `tools/generate_mazes.py` ile deterministik olarak üretilir
(7×7 hücre, hücre aralığı 2.0 m, duvar kalınlığı 0.2 m → koridor 1.8 m,
duvar yüksekliği 1.6 m). Dış sınır 14×14 m, tamamen kapalı; batı duvarında
tek giriş boşluğu ve 2.0 m derinliğinde giriş bölgesi vardır.

| Özellik | maze_a | maze_b | İster |
|---|---|---|---|
| Dış boyut | 14 × 14 m | 14 × 14 m | ≥ 12 × 12 m |
| Koridor genişliği | 1.8 m | 1.8 m | ≥ 2×0.85 m, ≤ 3 m |
| En kısa yol | 60 m | 30 m | ≥ 15 m |
| Dönüş sayısı | 17 | 7 | ≥ 4 |
| Çıkmaz sokak | 6 | 3 | ≥ 2 |
| Kavşak (derece ≥3) | var | var | ≥ 1 |
| Döngü | 4 bağımsız döngü | 3 | ≥ 1 |
| Gerçek hedef | 1 | 1 | 1 |
| Çeldiriciler | 2 (yakın-kırmızı + mavi) | 2 | ≥ 2 |

Aydınlatma: `maze_*_dim.sdf` ortam ışığını ve güneş ışığını düşürür
(ambient 0.42→0.16, sun 0.9→0.35); duvar/hedef renkleri değişmez.

### Ölçülü plan — `maze_a` (2 m ızgara)

```
y=+7  +---+---+---+---+---+---+---+
      |   |                   |   |
y=+5  +   +   +---+   +---+   +   +
      |       | T |   |           |
y=+3  +   +---+   +   +---+   +   +
      |           |       |       |
y=+1  +---+---+---+   +   +---+   +
  S→  | S         |   |           |
y=-1  +   +---+   +---+---+---+   +
      |   |       |               |
y=-3  +   +   +   +   +---+---+   +
      |   |       |           |   |
y=-5  +   +   +   +---+---+   +   +
      | N |                   | B |
y=-7  +---+---+---+---+---+---+---+
       x=-7  -5  -3  -1  +1  +3  +5  +7
```

| İşaret | Anlam | Hücre merkezi (m) | Panel konumu (m) |
|---|---|---|---|
| `S` | başlangıç (giriş bölgesi dışı) | araç: (−8.0, 0.0), yaw 0 | — |
| `T` | gerçek kırmızı hedef | (−2.0, 4.0) | (−2.0, 4.72), normal −y (güneyden yaklaşılır) |
| `N` | kırmızıya yakın çeldirici | (−6.0, −6.0) | (−6.0, −6.72), normal +y |
| `B` | mavi çeldirici | (6.0, −6.0) | (6.0, −6.72), normal +y |

### Ölçülü plan — `maze_b`

```
y=+7  +---+---+---+---+---+---+---+
      |                   | T     |
y=+5  +   +---+---+---+   +---+   +
      |       |       |   |       |
y=+3  +   +   +   +   +   +   +   +
      |   |       |   |       |   |
y=+1  +   +---+   +   +---+---+   +
      |           |           |   |
y=-1  +   +   +   +---+---+   +   +
  S→  | S |   |       |           |
y=-3  +   +   +---+   +   +---+---+
      | N |   |       |       |   |
y=-5  +---+   +   +---+   +   +   +
      | B     |           |       |
y=-7  +---+---+---+---+---+---+---+
       x=-7  -5  -3  -1  +1  +3  +5  +7
```

| İşaret | Anlam | Hücre merkezi (m) | Panel konumu (m) |
|---|---|---|---|
| `S` | başlangıç | araç: (−8.0, −2.0), yaw 0 | — |
| `T` | gerçek kırmızı hedef | (4.0, 6.0) | (3.28, 6.0), normal +x (batıdan yaklaşılır) |
| `N` | kırmızıya yakın çeldirici | (−6.0, −4.0) | (−6.0, −4.72), normal +y |
| `B` | mavi çeldirici | (−6.0, −6.0) | (−6.72, −6.0), normal +x |

Her iki labirentte hedef, başlangıç görüş alanından duvarlarla gizlenir;
yakın-kırmızı çeldirici keşif rotası üzerindeki bir çıkmaz sokaktadır.

Duvar konumları, hedef ve çeldirici konumları hiçbir düğümde veya parametre
dosyasında yoktur; düğümler yalnızca sensör verisi kullanır. `maze_metadata.yaml`
yalnızca **launch** ve **değerlendirme aracı** tarafından okunur.

## 8. Keşif algoritması (`maze_explorer`)

**Sınır tabanlı (frontier-based) keşif + A* + pure pursuit**, kendi
uygulamamız (`up_week3/planning.py`):

1. Lidar ışınları, EKF konumunda 0,10 m hücreli yerel doluluk haritasına işlenir.
2. Engel payı, araç yarıçapı ile güvenlik mesafesinin toplamından küçük olamaz.
3. Ulaşılabilir ve bilinmeyene komşu hücreler sınır adayı olur. Lidarın uzaktan gördüğü koridorlar da kamera incelemesi için sıraya girer.
4. A* rotası görüş hattı ile kısaltılır. Araç sıradaki noktaya dönerek ilerler.
5. Hız komutundan oluşacak 0,45 saniyelik hareketi üç adımda simüle eden sınır,
   lidar noktalarının gövde çarpışma kutusuna olan mesafesini değerlendirir.
   Planlayıcı `safety_distance` payını hedefler. Acil hız sınırı 4,5 cm'ye
   kadar yakın engellerde araç için güvenli hız ve yönü dener veya aracı
   boş alana doğru çeker.
6. Takılmada haritaya göre yeniden rota aranır. Ulaşılabilir bölge tükenirse araç yerinde dönerek hedef arar.

Kestirilen iz `/explorer/path` (`nav_msgs/Path`) olarak 2 Hz yayınlanır.
Labirentin önceden bilinmesi gerekmez; harita ve hedefler çalışma anında
sensörlerden üretilir.

## 9. Görsel hedef takibi

- Tespit 2. haftanın **`red_target_detector`** düğümüyle yapılır
  (`/vision/target_detected`, `/vision/target_offset`, `/vision/detections`,
  `/vision/debug_image`).
- `maze_explorer`, tespit edilen en büyük blobun sınır kutusu içindeki
  pikselleri HSV ile doğrular. Yalnızca **saf kırmızı** (H ≤ 2 veya
  H ≥ 178, S ≥ 80, V ≥ 45) kabul edilir. Normal ışıkta kaydedilen
  çeldirici görüntüsünün merkezinde OpenCV tonu H=10 ölçüldü.
  Renk doğrulaması geçmezse araç keşfe devam eder.
- Mesafe, panelin görünen genişliğinden iğne deliği modeliyle kestirilir:
  `Z = f · W / w_px`, `f = 0.5·640 / tan(35°)`. Eşleşen lidar ışınlarından panel doğrusu bulunur. Görüntüye sığmayan bir kenar, görünen kenar ve panel genişliğiyle tamamlanır.
- Hedef doğrulanınca `TRACK` moduna geçilir. Kontrol:
  `wz = −k_yaw · x_off`, `vy = −k_lateral · x_off`, ileri hız
  `vx = k_distance · (Z − Z_hedef)`, hızlar ve ivme `controller.yaml`
  sınırlarına ve lidar güvenlik mesafesine göre kırpılır.
- `|x_off| ≤ 0.10` ve `|Z − 1.0| ≤ 0.25 m` koşulu **5 s kesintisiz**
  sağlanırsa görev tamamlanır: araç durur ve `/mission/complete`
  (`std_msgs/Bool`, latched) `true` yayınlanır.
- Hedef 5 s görünmezse keşfe dönülür; hedef kaybolduğunda eski bbox ile
  ilerlenmez (durulur).

Kazançlar, hız limitleri, güvenlik mesafesi ve toleranslar
`config/controller.yaml` dosyasından yüklenir ve çalışma anında değiştirilebilir.
Geçersiz değerler reddedilir. Harita boyutu ve çözünürlüğü açılışta yüklenir.

```bash
ros2 param set /maze_explorer safety_distance 0.70
ros2 param set /maze_explorer max_linear_speed 2.5   # reddedilir (> 2.0)
ros2 param set /maze_explorer k_yaw 0.55
```

## 10. TF ağacı

```
odom ──(state_estimator, 30 Hz)──> base_link
base_link ──(robot_state_publisher)──> camera_link   (0.438, 0, 0)
base_link ──(robot_state_publisher)──> imu_link      (0, 0, 0)
base_link ──(robot_state_publisher)──> lidar_link    (0, 0, 0.265)
```

## 11. Düğümler

| Düğüm | Paket | Görev |
|---|---|---|
| `heartbeat_publisher` | up_week1 | 1 Hz `/up/heartbeat` yayını (1. hafta) |
| `heartbeat_subscriber` | up_week1 | heartbeat aboneliği ve log (1. hafta) |
| `camera_monitor` | up_week1 | kamera akışı sağlık kontrolü (1. hafta) |
| `red_target_detector` | up_week2 | HSV kırmızı hedef tespiti, `/vision/*` (2. hafta) |
| `odom_source` | up_week3 | gürültülü DVL benzeri hız + ham ölü hesap odometrisi |
| `state_estimator` | up_week3 | 6 durumlu EKF, `/odometry/filtered` + TF |
| `maze_explorer` | up_week3 | haritalama, frontier keşfi, sürüş, görsel servo, görev bitişi |
| `mission_evaluator` | up_week3 | ground truth ile başarım ölçümü, CSV/JSON/grafik |
| `robot_state_publisher` | ROS | `base_link`→sensör TF'leri |

## 12. Konu (topic) özeti

| Konu | Tip | Yön | Kaynak |
|---|---|---|---|
| `/clock` | `rosgraph_msgs/Clock` | Gazebo→ROS | bridge |
| `/camera/image_raw` | `sensor_msgs/Image` | Gazebo→ROS | kamera |
| `/sensors/scan` | `sensor_msgs/LaserScan` | Gazebo→ROS | lidar |
| `/sensors/imu` | `sensor_msgs/Imu` | Gazebo→ROS | IMU |
| `/sensors/contact` | `ros_gz_interfaces/Contacts` | Gazebo→ROS | temas |
| `/model/auv/cmd_vel` | `geometry_msgs/Twist` | ROS→Gazebo | maze_explorer |
| `/evaluation/ground_truth` | `nav_msgs/Odometry` | Gazebo→ROS | OdometryPublisher |
| `/evaluation/path` | `nav_msgs/Path` | iç | mission_evaluator |
| `/sensors/dvl` | `geometry_msgs/TwistStamped` | iç | odom_source |
| `/odometry/raw` | `nav_msgs/Odometry` | iç | odom_source |
| `/odometry/filtered` | `nav_msgs/Odometry` | iç | state_estimator |
| `/map` | `nav_msgs/OccupancyGrid` | iç | maze_explorer |
| `/explorer/path` | `nav_msgs/Path` | iç | maze_explorer |
| `/explorer/plan` | `nav_msgs/Path` | iç | maze_explorer |
| `/mission/complete` | `std_msgs/Bool` | iç | maze_explorer |
| `/vision/target_detected` | `std_msgs/Bool` | iç | red_target_detector |
| `/vision/target_offset` | `geometry_msgs/PointStamped` | iç | red_target_detector |
| `/vision/detections` | `vision_msgs/Detection2DArray` | iç | red_target_detector |
| `/vision/debug_image` | `sensor_msgs/Image` | iç | red_target_detector |
| `/up/heartbeat` | `std_msgs/String` | iç | heartbeat_publisher |

## 13. Parametre tabloları

### `config/estimator.yaml` (`state_estimator`)

| Parametre | Varsayılan | Anlam |
|---|---|---|
| `publish_rate` | 30.0 | çıkış frekansı [Hz] |
| `sensor_timeout` | 2.0 | sensör sessiz sayılma süresi [s] |
| `q_position` | 0.0025 | konum süreç gürültüsü [m²/s] |
| `q_linear_velocity` | 0.04 | hız süreç gürültüsü [(m/s)²/s] |
| `q_yaw` | 0.001 | yaw süreç gürültüsü [rad²/s] |
| `q_yaw_rate` | 0.02 | yaw hızı süreç gürültüsü [(rad/s)²/s] |
| `r_imu_yaw` | 0.0025 | IMU yaw ölçüm varyansı [rad²] |
| `r_imu_yaw_rate` | 0.01 | IMU jiroskop varyansı [(rad/s)²] |
| `r_dvl_vx`, `r_dvl_vy` | 0.01 | DVL hız varyansı [(m/s)²] |
| `initial_covariance` | [0.01, 0.01, 0.01, 0.25, 0.25, 0.10] | başlangıç kovaryans köşegeni |
| `initial_x/y/yaw` | launch’tan | başlangıç durumu |
| `odom_frame`, `base_frame` | odom, base_link | TF çerçeve kimlikleri |

### `config/odom_source.yaml`

| Parametre | Varsayılan | Anlam |
|---|---|---|
| `publish_rate` | 30.0 | DVL/raw odometri frekansı [Hz] |
| `noise_std_vx/vy` | 0.025 / 0.020 | hız Gauss gürültüsü [m/s] |
| `noise_std_wz` | 0.010 | yaw hızı gürültüsü [rad/s] |
| `velocity_scale_bias` | 1.015 | hız ölçek sapması |
| `yaw_rate_bias` | 0.012 | sabit yaw hızı bias'ı [rad/s] |
| `dropout_duration` | 5.0 | kesinti süresi [s] |
| `simulate_dropout` | false | kesintiyi başlat |
| `random_seed` | 7 | hız gürültüsü üreteci tohumu |
| `start_x/y/yaw` | launch’tan | ham odometri başlangıç durumu |

### `config/controller.yaml` (`maze_explorer`, özet)

| Parametre | Varsayılan | Anlam |
|---|---|---|
| `max_linear_speed` | 0.60 | ileri hız limiti [m/s] |
| `max_angular_speed` | 1.20 | yaw hızı limiti [rad/s] |
| `max_lateral_speed` | 0.25 | yanal hız limiti [m/s] |
| `acceleration_limit` | 1.00 | komut slew limiti [m/s²] |
| `map_resolution` / `map_size` | 0.10 / 40.0 | ızgara çözünürlüğü / boyutu |
| `robot_radius` | 0.50 | planlama yarıçapı [m] |
| `safety_distance` | 0.10 | minimum duvar mesafesi [m] |
| `inflation_radius` | 0.50 | engel şişirme [m] |
| `frontier_min_cells` | 3 | en küçük sınır kümesi |
| `replan_period` | 1.0 | yeniden planlama periyodu [s] |
| `waypoint_tolerance` | 0.30 | nokta toleransı [m] |
| `k_heading` | 1.80 | yönelim kazancı |
| `target_offset_tolerance` | 0.08 | \|x_off\| toleransı |
| `target_distance` | 1.00 | hedef mesafe [m] |
| `target_distance_tolerance` | 0.25 | mesafe toleransı [m] |
| `target_hold_time` | 5.0 | kesintisiz doğrulama süresi [s] |
| `target_width` | 1.20 | panel genişliği [m] |
| `target_lost_timeout` | 5.0 | hedef kayıp süresi [s] |
| `k_yaw`, `k_lateral`, `k_distance` | 0.45 / 0.15 / 0.35 | görsel servo kazançları |
| `hsv_max_hue` | 2 | saf kırmızı ton eşiği |
| `hsv_min_saturation`, `hsv_min_value` | 80 / 45 | renk eşikleri |
| `min_verified_area` | 120 | en küçük doğrulanmış alan [px²] |
| `mission_timeout` | 600 | görev zaman aşımı [s] |

## 14. Değerlendirme aracı

`mission_evaluator` (yalnızca burada ground truth kullanılır) şunları ölçer:

- görev başarısı ve simülasyon zamanına göre tamamlanma süresi,
- temas sensöründen çarpışma sayısı,
- gerçek yoldan kat edilen mesafe,
- füzyon ve ham odometri için ayrı konum RMSE'si,
- koşu sonundaki konum ve yönelim hatası (ve %3 eşiği),
- görev sonunda kamera–hedef yüzeyi mesafesi ve normalize merkez hatası,
- DVL 5 s kesildiğinde filtre hatasının değişimi.

Her koşu için `~/up_week3_runs/<run>.csv`, `.json`, `_trajectory.png`,
`_error.png` üretilir. Tam ölçüm seti (her labirent için 2 normal + 2 loş,
farklı başlangıç) tek komutla:

```bash
cd ~/ros2_ws
source install/setup.bash
src/up_week3/src/up_week3/tools/run_benchmark.sh          # 8 koşu
python3 src/up_week3/src/up_week3/tools/summarize_runs.py ~/up_week3_runs
```

Hedef ölçütler: başarı ≥ %80, çarpışma = 0, füzyon RMSE < ham RMSE,
son konum hatası < kat edilen yolun %3'ü.

### Sensör kesintisi testi

```bash
# Koşu sırasında:
ros2 param set /odom_source simulate_dropout true
# state_estimator: "DVL ... silent for more than 2.0 s" uyarısı
# 5 s sonra: "DVL is back; velocity updates resumed."
# mission_evaluator JSON -> dvl_dropout alanı
```

## 15. Demo / doğrulama kontrol listesi

| İster | Nasıl gösterilir |
|---|---|
| Tek launch ile her şey | `ros2 launch up_week3 week3.launch.py maze:=a` |
| İki labirentte otonom koşu | `maze:=a` ve `maze:=b` |
| Füzyonun katkısı | evaluator `_trajectory.png` ve `_error.png` |
| Yakın-kırmızı çeldiriciden kaçınma | `/vision/debug_image` + explorer logu "Rejected red candidate" |
| Sensör kesintisi davranışı | `simulate_dropout` + terminal logları |
| Canlı parametre değişimi | `ros2 param set /maze_explorer ...` |
| Loş aydınlatmada görev | `lighting:=dim` |
| 1./2. hafta işlevleri | `/up/heartbeat`, `camera_monitor` logları, `/vision/*` |
| RViz iz | `config/week3.rviz` (tahmini iz + kamera) |

Dört simülasyon görüntüsü ve aday anlatımlı demo çekim akışı [docs/README.md](docs/README.md) dosyasında yer alır.

## 16. Dış kaynaklar ve yapay zekâ desteği

- ROS 2 Humble ve Gazebo Fortress resmî dokümantasyonu (plugin adları,
  `ros_ign_bridge` konu eşlemesi).
- 1. ve 2. hafta kendi çalışmalarımız (heartbeat, camera_monitor,
  red_target_detector, dünya üretimi).
- Başlangıç iskeletinde OpenCode, bu sürümün model, keşif, kontrol, değerlendirme,
  test ve dokümantasyon düzenlemelerinde Codex desteği kullanıldı.
