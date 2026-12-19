# factory_security_robot — Depoda devriye gezen ve anomalileri fotoğraflayan güvenlik robotu

[![CI](https://github.com/Ssnrgz/factory_security_robot/actions/workflows/ci.yml/badge.svg)](https://github.com/Ssnrgz/factory_security_robot/actions/workflows/ci.yml)

ROS 2 Humble ve Gazebo 11 üzerinde, bu paket için tasarlanmış **FSR rover** (Ackermann direksiyonlu) **AWS Small Warehouse** dünyasında Nav2 ile sürekli devriye gezer. Devriye boyunca LiDAR'ın gördüğünü referans haritayla karşılaştırır. Haritada olmayan bir nesne (yola bırakılmış bir koli, bir varil) ya da hareket eden bir şey gördüğünde, o nesneyi kameranın görüntüsünde kutu içine alarak fotoğraflar. Fotoğrafı, nesnenin harita konumu ve zamanıyla birlikte bir oturum günlüğüne yazar.

Robot modeli (`urdf/fsr_rover.urdf.xacro`) tamamen temel geometrilerden (kutu, silindir) kurulur; dışarıdan alınmış mesh yoktur. Dingil mesafesi 0,3515 m, iz genişliği 0,406 m, tekerlek yarıçapı 0,0625 m ve direksiyon sınırı 0,60 rad'dır; Nav2 ayarları bu ölçülere göre yapılmıştır. Gövdede 360° 2B LiDAR (15 Hz, 20 m) ve ileri bakan 640×480 RGB kamera vardır.

*English summary below.*

---

## Nasıl çalışır

```
Gazebo (AWS depo + FSR rover)  ── /scan, /front_camera, /odom ──►  Nav2 (AMCL + SmacHybrid + RPP)
                                                                     ▲  follow_waypoints
maps/aws_warehouse.yaml ── /map ──► dynamic_obstacle_detector        │
                                     │  kümeleme → harita karşılaştırma → doğrulama → kayıt
                                     ▼                               patrol_manager_node
               ~/factory_security_snapshots/<oturum>/anomaly_###_<tür>_<n>.jpg + anomalies.jsonl
```

1. **Referans harita (`maps/aws_warehouse.*`).** `scripts/world_to_map.py`, dünyanın çarpışma geometrisini robotun yüksekliğinde (0,05–0,45 m) dilimler ve dünya koordinatında, ikili bir harita üretir. Robotun erişemediği her yer (raf içleri, dış duvarın ötesi) dolu sayılır. SLAM haritası bu iş için uygun değildir: kenarları bulanıktır ve "haritada olmayan nesne" kararı haritanın keskinliğine dayanır.
2. **Devriye (`config/patrol_waypoints.yaml`).** Şarj istasyonundan çıkan robot, 17 noktalı ve planlanan yolla yaklaşık 58 m'lik bir döngüyü tekrar tekrar dolaşır: sol koridor, orta koridor ve raf önü. Her bacak SmacPlannerHybrid ile (dönüş yarıçapı 0,95 m) çevrimdışı planlanarak doğrulandı. Üç noktada kısa geri manevra yapılır.
3. **Haritada olmayan nesne.** LiDAR kümelerinin her noktası harita çerçevesine taşınır. Noktaların en az %60'ı haritadaki her şeyden `0,30 m + 0,04 × menzil` daha uzaktaysa küme yenidir. Menzile bağlı pay, uzaktaki yön hatasının (6 m'de 0,54 m) yanlış alarm üretmesini engeller.
4. **Hareketli nesne.** Haritada olmayan bir kümenin `odom` çerçevesinde 0,5 s'lik pencerede ölçülen hızı 0,22 m/s'yi aşarsa, küme "moving" sayılır. Kameradaki hareket algılama (MOG2) tek başına yetmez; arka planı öğrenirken her şeyi hareketli görür.
5. **Doğrulama ve tekilleştirme (`AnomalyRegistry`).** Aday, art arda 3 taramada görülmelidir. Anomaliler harita konumuyla saklanır ve 0,8 m içindeki gözlemler aynı nesne sayılır. Böylece bir nesne bir kez fotoğraflanır; sonraki turlarda yeniden fotoğraflanmaz. Robot nesneye %40 daha fazla yaklaşırsa daha yakın bir fotoğraf eklenir. İstenirse `rephoto_after_sec` ile belirli aralıklarla yeniden çekim de açılabilir.
6. **Fotoğraf.** Nesne, kamera iç parametreleri (`camera_info`) ve TF ile görüntüye izdüşürülür ve kutu içine alınır. Görüntünün üstüne anomali numarası, türü, uzaklığı ve harita konumu yazılır. Her fotoğraf için `anomalies.jsonl` dosyasına bir JSON satırı eklenir; aynı satır `/security/anomaly` konusunda da yayınlanır.

| Konu | Tür | İçerik |
| --- | --- | --- |
| `/security/anomaly` | `std_msgs/String` | Her fotoğraf için JSON (id, tür, harita konumu, robot pozu, uzaklık, kutu, dosya) |
| `/security/snapshot_saved` | `std_msgs/String` | Kaydedilen fotoğrafın yolu |
| `/security/anomaly_markers` | `MarkerArray` | Bilinen anomaliler, harita üzerinde (RViz) |
| `/dynamic_obstacles/markers`, `/alert`, `/debug_image` | | Anlık kümeler, yakın tehlike uyarısı, kamera hata ayıklama görüntüsü |

## Çalıştırma

```bash
rosdep install --from-paths src --ignore-src -y   # aws_robomaker_small_warehouse_world dahil
colcon build --packages-select factory_security_robot
source install/setup.bash

# 1. Simülasyon. test_objects:=true haritada olmayan 4 nesne koyar (test_objects/objects.yaml).
ros2 launch factory_security_robot simulation.launch.py test_objects:=true

# 2. Devriye: Nav2 + AMCL + anomali kaydı + RViz (varsayılan harita maps/aws_warehouse.yaml)
ros2 launch factory_security_robot patrol.launch.py
```

Ekransız çalıştırmak için `gui:=false` ve `rviz:=false` kullanılır. Haritayı yeniden üretmek için:

```bash
GAZEBO_MODEL_PATH=$(ros2 pkg prefix aws_robomaker_small_warehouse_world)/share/aws_robomaker_small_warehouse_world/models \
  python3 scripts/world_to_map.py worlds/aws_factory_saved.world maps/aws_warehouse   # pip install pycollada
```

Başka bir ortamı haritalamak için `slam.launch.py` (SLAM Toolbox + `auto_mapper_node`) hâlâ kullanılabilir.

## Doğrulama

**Uçtan uca (Gazebo, ekransız):** yük altındaki bir makinede (aynı anda başka bir Gazebo simülasyonu çalışırken), `test_objects:=true` ile yapıldı.

- **Fotoğraflar:** Robot ilk turda 17 noktanın 10'una ulaştı (yaklaşık 43 m). Dört test nesnesinin dördü de fotoğraflandı ve kutuyla işaretlendi: koli 1,4 m'den, yağ varili 2,8 m'den, alet çantası 3,5 m'den. Koni yığını üç kez fotoğraflandı (5,9, 3,5 ve 2,1 m); her yeni fotoğraf bir öncekinden daha yakındı. Nesnelerin harita konumu gerçek konumlarından 0,13–0,46 m sapıyordu.
- **Yanlış alarmlar:** 3 yanlış alarm çıktı. Biri, haritada yanlış yerde duran transpaletti; harita hatası düzeltildi. Diğer ikisi 5–6 m uzaktaki raf direkleriydi; artık nesneler 4,5 m içinde değerlendiriliyor. Bu iki düzeltmeden sonra tam tur yeniden koşturulmadı.
- **Yerelleştirme:** Sonraki koşularda rota boyunca AMCL hatası 0,04–0,34 m arasındaydı.
- **Henüz doğrulanmadı: tam tur.** Uzun koşularda Nav2'nin kontrolcüsü bir noktadan sonra AMCL'nin `map→odom` dönüşümünü almayı bırakıyor; aynı anda açılan yeni bir dinleyici ise dönüşümü almaya devam ediyor. Bu durumda hedef kontrolü başarısız oluyor, kurtarma davranışları devreye giriyor ve robot rotadan çıkıyor. Bu durum FastDDS (paylaşımlı bellek ve yalnız UDP) ile CycloneDDS'te, birleşik ve ayrık Nav2 süreçlerinde görüldü. Nedeni bulunamadı.

**Bu çalışma sırasında bulunan ve düzeltilen hatalar:**

- **Robot komutsuz ilerliyordu.** Ackermann eklentisi hız PID'ini 50 Hz'de, tekerlek açısal hızı üzerinden çalıştırır. P = 150 bu aralıkta kararsızdı; salınım, hiç `cmd_vel` yokken robotu 0,1–0,16 m/s ileri itiyordu (boş dünyada da). P = 1 ile robot duruyor ve 0,8 m/s ile −0,4 m/s komutlarını izliyor.
- **Harita Nav2'ye hiç ulaşmıyordu.** Humble'daki `nav2_bringup` yalnızca parametre dosyasında var olan anahtarları yeniden yazar. `map_server.yaml_filename` olmadığı için `map:=` argümanı yok sayılıyor ve yerelleştirme hiç ayağa kalkmıyordu.
- **Eski 44 nokta bu dünyaya uymuyordu.** Gerçek geometriden üretilen haritada 8 nokta rafların içinde kalıyordu; birçoğunun engele uzaklığı 0,3 m'nin altındaydı.
- **AMCL kayboluyordu.** Varsayılan odometri gürültüsüyle (alpha 0,2) parçacık bulutu 60 s'de 9 m²'ye yayıldı ve AMCL benzer görünen orta koridora atladı. Kaydedilen sürüş aynen tekrar oynatıldığında 0,05 değeri hatayı ortanca 0,06 m, en çok 0,17 m'ye indirdi.
- **Transpalet haritada yanlış yerdeydi.** Kayıtlı dünyalarda Gazebo, modelleri `<state>` bloğundaki konuma yerleştirir; transpalet orada 1,9 m kaymış ve 90° dönmüş. `world_to_map.py` artık bu konumu kullanıyor.
- **Uzak raf direkleri "yeni nesne" sanılıyordu.** 6 m'de 0,5 m'lik yerelleştirme kayması yanlış alarma yol açtı. Nesneler artık 4,5 m içinde değerlendiriliyor; rotadaki her nokta zaten daha yakından görülüyor.
- **Reddedilen hedef tur sayılıyordu.** Tur sayacı artık Nav2 hedefi kabul ettiğinde artıyor.

**Birim testleri:** 15'i yeni olmak üzere 39 test (`colcon test`):

- Harita mesafe alanı ve menzile bağlı tolerans.
- Anomali kaydı: doğrulama, aynı taramayı tek sayma, sonraki turda yeniden çekmeme, yaklaşınca yeniden çekme, hareketli nesne hız sınırı.
- Kamera izdüşümü; JPEG ve JSONL yazımı.
- Kümeleme ve hız.
- `test_patrol_map.py`: harita ikili ve dünya çerçevesinde mi, her devriye noktasında en az 0,45 m boşluk var mı?

CI her PR'da `ros:humble` içinde `-Werror` ile derler ve testleri çalıştırır.

```bash
colcon test --packages-select factory_security_robot && colcon test-result --verbose
```

---

## English summary

The FSR rover, an Ackermann-steered robot designed for this package, patrols the AWS Small Warehouse in Gazebo 11 with Nav2 (AMCL, SmacPlannerHybrid, Regulated Pure Pursuit). While it patrols, it compares every LiDAR cluster with a reference map. When it finds something that is not on the map, or that moves, it photographs it with the object boxed in the camera image and logs it.

- **Robot:** `urdf/fsr_rover.urdf.xacro` is built from boxes and cylinders only, with no third-party meshes: wheelbase 0.3515 m, track 0.406 m, wheel radius 0.0625 m, steering limit 0.60 rad (what Nav2 is tuned for), a 360° 2D LiDAR and a forward 640×480 camera. In Gazebo it drives like the earlier model: no creep at rest (2 mm in 10 s), 1.83 m in 4 s at 0.5 m/s, straight within 0.002 rad.
- **Reference map:** `scripts/world_to_map.py` slices the world's collision geometry at robot height into an exact, binary, world-frame map (`maps/aws_warehouse.*`).
- **Route:** a 17-point loop (~58 m as planned) whose legs were all planned offline with the robot's Hybrid-A* planner.
- **Anomaly rule:** at least 60% of a cluster's points must lie more than 0.30 m + 4% of the range from the map. "Moving" also needs a LiDAR speed above 0.22 m/s; camera motion alone is not enough.
- **Registry:** a candidate is confirmed after 3 scans and remembered by map position (0.8 m), so an object is photographed once rather than every scan or lap. It is photographed again when the robot is 40% closer, or optionally every `rephoto_after_sec`.
- **Output:** `~/factory_security_snapshots/<session>/anomaly_###_<kind>_<n>.jpg` plus `anomalies.jsonl`, with the same JSON published on `/security/anomaly`, and RViz markers on `/security/anomaly_markers`.
- **Run:** `ros2 launch factory_security_robot simulation.launch.py test_objects:=true`, then `ros2 launch factory_security_robot patrol.launch.py`.
- **End-to-end check:** on a loaded machine (another Gazebo simulation was running at the same time), with `test_objects:=true`.
  - **Photos:** in the first lap the robot reached 10 of 17 waypoints (~43 m). All 4 test objects were photographed with a correct box. Each new photo of the cone stack was closer than the last (5.9, 3.5 and 2.1 m). Map positions were 0.13–0.46 m from the true ones.
  - **False alarms:** there were 3, all from causes that are now fixed: the pallet-jack map bug and two shelf posts 5–6 m away (anomalies are now judged within 4.5 m). A full run has not been repeated since these fixes.
  - **Localisation:** AMCL error along the route was 0.04–0.34 m in later runs.
  - **Not yet verified: a full lap.** In long runs Nav2's controller stops receiving AMCL's `map→odom` while a fresh listener still gets it. Goal checks then fail and recoveries push the robot off the route. This was seen with FastDDS (shared memory and UDP-only) and CycloneDDS, composed or not. The cause has not been found.
- **Bugs fixed along the way:**
  - The robot crept forward with no command (unstable 50 Hz wheel-speed PID; P 150 → 1).
  - `map:=` never reached map_server (missing `map_server.yaml_filename` key).
  - 8 of the old 44 waypoints were inside shelves.
  - AMCL jumped to the look-alike aisle (odometry alphas 0.2 → 0.05; on the same recorded drive: max error 9.6 m → 0.17 m).
  - The map put the pallet jack where its `<model>` says, but Gazebo uses the saved `<state>` pose (1.9 m and 90° apart).
  - Shelf posts 6 m away were flagged after a 0.5 m localisation slip (objects are now judged within 4.5 m).
  - A rejected goal counted as a lap.

---


## Üçüncü taraf varlıklar / Third-party assets

| Varlık / Asset | Kaynak / Source | Lisans / License |
| --- | --- | --- |
| Depo modelleri (raf, zemin, duvar…) / warehouse models | [aws-robotics/aws-robomaker-small-warehouse-world](https://github.com/aws-robotics/aws-robomaker-small-warehouse-world), apt/rosdep ile kurulur | MIT-0 |

Robot modeli, kod ve yapılandırma bu depoya özgüdür; depo yalnızca AWS depo modellerini harici paket olarak kullanır. / The robot model, code and configuration are this repository's own; only the AWS warehouse models come from an external package.
