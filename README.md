# sim — Yarış pisti simülasyonu (ROS 2 Humble, Gazebo 11)

[![CI](https://github.com/Ssnrgz/sim/actions/workflows/ci.yml/badge.svg)](https://github.com/Ssnrgz/sim/actions/workflows/ci.yml)

> **TEKNOFEST Robotaksi yarışması için hazırlandı / Built for the TEKNOFEST Robotaxi competition.**

Tam boy bir Ackermann aracını, tünelli ve beton bariyerli yarış pistinde (`yaris_tunel`) hazır ROS 2 paketleriyle sürdürmek için senaryo paketi. Projenin özgün kısmı bu depoda; hazır paketler apt'ten veya `sim.repos` üzerinden kaynağından gelir, kopyalanmaz.

| Bileşen | Kaynak |
| --- | --- |
| Pist dünyası, araç modeli, launch ve ayar dosyaları, harita üretici, `cmd_vel` dönüştürücü | **bu depo** (`yarisma_sim/`) |
| Gazebo, Nav2, slam_toolbox, robot_localization, pointcloud_to_laserscan, Velodyne eklentisi | apt (rosdep kurar) |
| LIO-SAM, rf2o_laser_odometry, trafik ışığı modeli | `sim.repos` (isteğe bağlı) |

## Kurulum

```bash
mkdir -p ~/yarisma_ws/src && cd ~/yarisma_ws/src
git clone https://github.com/Ssnrgz/sim.git
vcs import < sim/sim.repos            # isteğe bağlı: LIO-SAM, rf2o, trafik ışığı
cd ~/yarisma_ws
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
source install/setup.bash
```

Pistteki beton bariyer modelleri Gazebo model veritabanından ilk açılışta otomatik indirilir; bağlantı yavaşsa ilk açılış bir dakika kadar sürebilir.

## Çalıştırma

```bash
ros2 launch yarisma_sim sim.launch.py                 # Gazebo + araç + /scan
ros2 launch yarisma_sim nav.launch.py                 # Nav2: RViz'den "2D Goal Pose" ver
ros2 launch yarisma_sim sim.launch.py rviz:=true      # RViz ile birlikte
```

| Senaryo | Komutlar |
| --- | --- |
| Elle sürüş | `sim.launch.py` + `ros2 run teleop_twist_keyboard teleop_twist_keyboard` |
| Hazır haritada otonom sürüş | `sim.launch.py` + `nav.launch.py` |
| slam_toolbox ile haritalama | `sim.launch.py` + `slam.launch.py` + teleop, sonra `map_saver_cli` |
| EKF odometrisi (tekerlek + IMU, ± rf2o) | `sim.launch.py odom_tf:=false` + `localization.launch.py [rf2o:=true]` |
| LIO-SAM 3B LiDAR-IMU SLAM | `sim.launch.py odom_tf:=false` + `lio_sam.launch.py` |
| Trafik ışığı | `traffic_light.launch.py x:=.. y:=..` → `/traffic_light_state` |

## Araç

`urdf/arac.urdf.xacro` kendi yazdığımız, parametrik bir modeldir: aks mesafesi 1,8 m, iz genişliği 1,2 m, tekerlek yarıçapı 0,3 m, azami direksiyon 0,55 rad (en küçük dönüş yarıçapı 2,9 m). `base_footprint` arka aksın altındadır; bisiklet modeli bu noktada tam doğrudur.

| Sensör | Topic | Not |
| --- | --- | --- |
| Velodyne VLP-16 | `/velodyne_points` | 16 × 900 ışın, ±15° dikey, 10 Hz |
| 2B tarama | `/scan` | VLP-16'dan, zeminden 0,4–2,3 m yükseklik dilimi |
| IMU | `/imu/data` | LiDAR ile aynı noktada (LIO-SAM dış parametreleri birim matris) |
| GPS | `/gps/fix` | |
| ZED2 benzeri stereo | `/zed2/left/{image_raw,depth/image_raw,points}`, `/zed2/right/image_raw` | 110° FOV, 0,12 m taban |
| Odometri | `/odom` | Ackermann sürüş eklentisi |

**`cmd_vel` dönüştürücü:** Gazebo'nun Ackermann eklentisi `angular.z` değerini dönüş hızı değil **direksiyon açısı** olarak okur. Nav2 ve teleop ise dönüş hızı gönderir. `twist_to_ackermann` düğümü `δ = atan(ω·L/|v|)` dönüşümünü yapar. 0,5 s komut gelmezse aracı durdurur.

## Harita

`maps/yaris_tunel.*` sürüşle değil, **dünya dosyasından** üretilir. `world_to_map` her çarpışma şeklini `/scan`'in gördüğü yükseklik dilimiyle kesip ızgaraya basar:

```bash
ros2 run yarisma_sim world_to_map src/sim/yarisma_sim/worlds/yaris_tunel.world maps/yaris_tunel
```

Haritayı canlı LiDAR ile doğruladık: araç pistte 3 m/s hızla giderken alınan 4208 tarama noktasının medyan sapması 0 m çıktı. Noktaların %87'si 0,15 m, %95,5'i 0,30 m içinde. Testler, depodaki haritanın dünyadan yeniden üretilenle bayt bayt aynı olduğunu denetler; pist değişip harita güncellenmezse CI kırmızı olur.

## Nav2 ayarları

Ackermann bir araç yerinde dönemez. Bu yüzden:

- **Planlayıcı:** SmacPlannerHybrid; Dubins modeli, en küçük dönüş yarıçapı 3,5 m.
- **Kontrolcü:** Regulated Pure Pursuit; yerinde dönme ve kendiliğinden geri gitme kapalı.
- **Araç şekli:** gerçek gövde poligonu.
- **Davranış ağaçları:** spin kurtarması çıkarıldı; yerine bekleme ve 1 m geri gitme var.
- **AMCL:** pistin başlangıç konumundan başlar. `likelihood_field_prob` lazer modeli kullanılır. Nav2'nin varsayılan `likelihood_field` modeli ışın skorlarını topladığı için bu bariyer koridorlarında 1,2 m yanlış bir konum, doğru konumun ağırlığının yaklaşık %85'ini alıyordu. Sonuçta AMCL 1–4 m kayıyordu; ölçüm ayrıntıları `config/nav2_params.yaml` içinde.

Simülasyonda ölçülen sonuçlar (Gazebo'daki gerçek konuma göre):

| Rota | Sürülen yol | AMCL hatası (ort. / en çok) | Hedefe uzaklık |
| --- | --- | --- | --- |
| Başlangıç → (15, 30), köşeli | 51,6 m | 0,07 / 0,17 m | 0,65 m |
| Başlangıç → (−29,3, 31,5), pistin karşı ucu | 76,2 m | 0,05 / 0,25 m | 0,81 m |

Hedef yönü, aracın oraya varabileceği bir yön olmalıdır. Örneğin geliş yönüne dik bir hedef, dar pistte yerinde dönülemeyeceği için birkaç geri gitme denemesinden sonra iptal edilir.

## Orijinal senaryodan farklar

Hazır paketlere yapılan özelleştirmeler korunarak buraya taşındı. Çalışmayan kısımlar düzeltildi:

| Önceki durum | Şimdi |
| --- | --- |
| Depoda navigation2, rtabmap, LIO-SAM gibi ~5000 dosyalık üçüncü taraf kodu vardı | Bunlar apt'ten veya `sim.repos` ile kaynağından geliyor |
| Kök launch dosyaları depoda olmayan modelleri istiyordu (`polaris_ranger_ev`, `utv_control.urdf`) | Kendi araç modelimiz kullanılıyor |
| Pist zemini eksik bir dokuya (`model://harita_genis`) bağlıydı, bir dünyada başka bilgisayarın mutlak yolu vardı | Gazebo'nun yerleşik malzemesi kullanılıyor, mutlak yol yok |
| VLP-16 dikey açısı yorumda ±15°, değerde ±5,8° idi; LIO-SAM ise 1800 sütun bekliyordu ama LiDAR 400 veriyordu | ±15°, 900 sütun; testler ikisinin eşleştiğini denetler |
| Velodyne eklentisinde ROS 1 parametre adları (`topicName`) vardı; ROS 2 bunları yok sayar, bulut `/velodyne_points`'e gitmezdi | `~/out:=velodyne_points` |
| LIO-SAM'de `odomTopic: odom_rf2o` (bu LIO-SAM'in kendi çıktısı, rf2o ile çakışır), yerçekimi 10, ivme gürültüsü 100 | Düzeltildi, gerekçeleri `config/lio_sam.yaml` başında |
| Haritalar (`harita_23_Eylul`, `ilk`) yaklaşık 27 × 23 m'lik başka bir alana aitti | Pistin haritası dünyadan üretiliyor |
| Trafik ışığı da `/robot_description`'a yayın yapıyordu, aracınkini eziyordu | Kendi ad alanında |

## Testler

```bash
colcon test --packages-select yarisma_sim && colcon test-result --verbose
```

Testler 23 kontrol içerir: URDF; dönüştürücü matematiği; dünya varlıkları; haritanın güncelliği; ayarlardaki her çerçeve adının URDF'de bulunması; LiDAR çözünürlüğünün LIO-SAM ve `/scan` ile tutarlılığı; planlayıcının dönüş yarıçapı; AMCL başlangıç konumu ve lazer modeli; davranış ağaçlarında spin olmaması; launch dosyalarının yüklenmesi. CI bunları her PR'da `ros:humble` içinde çalıştırır.

LIO-SAM ve trafik ışığı launch dosyaları bu ortamda denenmedi (LIO-SAM GTSAM ister); ayarları elle gözden geçirildi.

---

## English summary

Scenario package for driving a full-size Ackermann car on the `yaris_tunel` race track in Gazebo 11 with off-the-shelf ROS 2 Humble stacks:

- **Stacks:** Nav2, slam_toolbox, robot_localization, pointcloud_to_laserscan, and optionally LIO-SAM and rf2o.
- **Original code (`yarisma_sim/`):** vehicle URDF (VLP-16, IMU, GPS, stereo camera), launch files and configs, a `cmd_vel` → steering-angle converter, and a tool that rasterizes the Nav2 map directly from the world file.
- **Third-party code:** installed by rosdep or imported with `sim.repos`; nothing is vendored.
- **Tests:** they check that every frame, LiDAR resolution and turning radius in the configs agrees with the URDF, and that the committed map is up to date with the world.
