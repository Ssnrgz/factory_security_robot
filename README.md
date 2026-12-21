# factory_security_robot — Depoda devriye gezen ve anomalileri fotoğraflayan güvenlik robotu

[![CI](https://github.com/Ssnrgz/factory_security_robot/actions/workflows/ci.yml/badge.svg)](https://github.com/Ssnrgz/factory_security_robot/actions/workflows/ci.yml)

> **Dönem projesi / Term project.**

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
2. **Devriye (`config/patrol_waypoints.yaml`).** Şarj istasyonundan çıkan robot, 17 noktalı ve planlanan yolla yaklaşık 57 m'lik bir döngüyü tekrar tekrar dolaşır: sol koridor, orta koridor ve raf önü. Her bacak SmacPlannerHybrid ile (dönüş yarıçapı 0,95 m) çevrimdışı planlanarak doğrulandı. Üç noktada kısa geri manevra yapılır.
3. **Haritada olmayan nesne.** Önce taramanın tamamı haritaya oturtulur (`ScanMatcher`): AMCL'nin verdiği konumun ±0,4 m ve ±4,6° çevresinde, noktaların haritaya en iyi uyduğu konum aranır. AMCL'nin 0,2 m ve 3°'lik hatası, 4 m'deki bir raf direğini tolerans kadar kaydırmaya yeter; bu düzeltme olmadan raf direkleri "yeni nesne" sanılıyordu. Düzeltilmiş konumla bile taramanın %60'ından azı haritaya oturuyorsa robot konumunu kaybetmiştir ve o taramada anomali kararı verilmez. Sonra her LiDAR kümesinin noktaları harita çerçevesine taşınır; noktaların en az %60'ı haritadaki her şeyden `0,30 m + 0,04 × menzil` daha uzaktaysa küme yenidir.
4. **Hareketli nesne.** Haritada olmayan bir kümenin `odom` çerçevesinde 0,5 s'lik pencerede ölçülen hızı 0,22 m/s'yi aşarsa, küme "moving" sayılır. Kameradaki hareket algılama (MOG2) tek başına yetmez; arka planı öğrenirken her şeyi hareketli görür. Bilinen, duran bir anomalinin üstünde görülen "hareket" o nesneye sayılır: robot yanından geçerken kolinin görünen yüzü değişir ve kümenin merkezi kayar.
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
sudo apt install --only-upgrade ros-humble-tf2 ros-humble-tf2-ros   # >= 0.25.24 gerekli (tf2 kilitlenmesi)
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

**Uçtan uca (Gazebo, ekransız):** `test_objects:=true` ile 33 dakika (sim zamanıyla 1990 s), yükü düşük bir makinede.

- **Tam tur:** Robot 572 m yol aldı ve 169 devriye noktasına ulaştı; atlanan nokta yok. Bu 9 tam tur demek, 10. tur da başlamıştı. Robot hiç takılmadı: "başlangıç noktası engelde" ya da başarısız geri gitme hiç olmadı. RPP 12 kez önünde engel gördü; hepsinden kendisi kurtuldu.
- **Fotoğraflar:** Dört test nesnesinin dördü de bulundu. Her nesne bir kez fotoğraflandı; yalnızca robot ona belirgin biçimde yaklaşınca yeni fotoğraf eklendi. Toplam 8 fotoğraf çekildi; her nesne her turda çekilseydi 36 olurdu. Fotoğraflanan konumlar gerçek konumdan 0,15–0,29 m uzakta.
- **Yanlış alarm:** Hiç yok. Her fotoğraf bir test nesnesine ait.
- **Yerelleştirme:** AMCL hatası ortanca 0,05 m, %95'lik dilimde 0,09 m, en fazla 0,15 m.
- **Sınırlar:** Bu bir simülasyon sonucudur ve tek bir uzun koşudur. Hareketli nesne kuralı uçtan uca değil, birim testleriyle doğrulandı (dünyada yürüyen bir model yok). Gerçek robotta odometri gürültüsü (AMCL alfaları) ölçülüp yeniden ayarlanmalıdır.

**Bu çalışma sırasında bulunan ve düzeltilen hatalar:**

- **Robot komutsuz ilerliyordu.** Ackermann eklentisi hız PID'ini 50 Hz'de, tekerlek açısal hızı üzerinden çalıştırır. P = 150 bu aralıkta kararsızdı; salınım, hiç `cmd_vel` yokken robotu 0,1–0,16 m/s ileri itiyordu (boş dünyada da). P = 1 ile robot duruyor ve 0,8 m/s ile −0,4 m/s komutlarını izliyor.
- **Harita Nav2'ye hiç ulaşmıyordu.** Humble'daki `nav2_bringup` yalnızca parametre dosyasında var olan anahtarları yeniden yazar. `map_server.yaml_filename` olmadığı için `map:=` argümanı yok sayılıyor ve yerelleştirme hiç ayağa kalkmıyordu.
- **Eski 44 nokta bu dünyaya uymuyordu.** Gerçek geometriden üretilen haritada 8 nokta rafların içinde kalıyordu; birçoğunun engele uzaklığı 0,3 m'nin altındaydı.
- **AMCL kayboluyordu.** Varsayılan odometri gürültüsüyle (alpha 0,2) parçacık bulutu 60 s'de 9 m²'ye yayıldı ve AMCL benzer görünen orta koridora atladı. Kaydedilen sürüş aynen tekrar oynatıldığında 0,05 değeri hatayı ortanca 0,06 m, en çok 0,17 m'ye indirdi.
- **Transpalet haritada yanlış yerdeydi.** Kayıtlı dünyalarda Gazebo, modelleri `<state>` bloğundaki konuma yerleştirir; transpalet orada 1,9 m kaymış ve 90° dönmüş. `world_to_map.py` artık bu konumu kullanıyor.
- **Uzak raf direkleri "yeni nesne" sanılıyordu.** 6 m'de 0,5 m'lik yerelleştirme kayması yanlış alarma yol açtı. Nesneler artık 4,5 m içinde değerlendiriliyor; rotadaki her nokta zaten daha yakından görülüyor.
- **Reddedilen hedef tur sayılıyordu.** Tur sayacı artık Nav2 hedefi kabul ettiğinde artıyor.
- **Tam tur dakikalar içinde donuyordu (tf2 kilitlenmesi).** Uzun koşularda AMCL'nin ve costmap'lerin TF tamponu donuyor, Nav2 hedefe vardığını anlayamıyor ve kurtarma manevraları robotu rotadan çıkarıyordu. Donma anında alınan thread yığınları, tf2'nin `Buffer::waitForTransform` ile `BufferCore::testTransformableRequests` arasındaki AB-BA kilitlenmesini gösterdi; düzeltme tf2 0.25.24'te. `package.xml` artık bu sürümü istiyor ve `patrol.launch.py` eski sürümde açık bir uyarı verip güncelleme komutunu yazıyor.
- **Raf direkleri hâlâ yanlış alarm veriyordu.** Robot gerçek konuma konduğunda harita LiDAR'la birebir örtüşüyordu; alarmlar AMCL'nin 0,2 m / 3°'lik hatasından geliyordu. Algılayıcı artık taramayı haritaya oturtup konumu düzeltiyor (yukarıda 3. adım).
- **Koli için ikinci kayıt ve sahte "hareketli" alarm.** Uzaktan ve kaymış konumla görülen koli ayrı bir anomali sayılmış, görünen yüzü değişince de "hareketli" sanılmıştı. Konum düzeltmesi ve duran anomalinin üstündeki hareketin o nesneye sayılması ikisini de giderdi.
- **Spin bir Ackermann aracı için anlamsızdı.** Varsayılan kurtarma ağacındaki yerinde dönüş her seferinde zaman aşımına uğruyor ve robotu engellere yaklaştırıyordu. `behavior_trees/navigate_ackermann.xml` maliyet haritalarını temizler, bekler ve kısa, yavaş bir geri gitme yapar.
- **Dar geçitte ve köşede takılma.** Çöp konteyneri ile raf arasındaki 1,2 m'lik geçitten geçen yol ortada değildi (y 6,9 → 6,8). Nav2 footprint'i gerçek robottan 15 cm uzundu; robot köşeye birkaç santim yaklaşınca "çarpışmada" sayılıyor, planlayıcı başlamayı ve geri gitme hareketi reddediyordu. Footprint artık gerçek ölçü + 2 cm; engelden uzak durmayı inflation ve `cost_penalty: 3.0` sağlıyor.
- **AMCL doğruluğu.** 180 ışın, her 0,1 m / 0,1 rad'da güncelleme ve 0,02 odometri gürültüsü: kayıtlı sürüşte en büyük hata 0,12 m'den 0,07 m'ye indi.
- **Paket optimizasyonsuz derleniyordu.** Derleme türü verilmediğinde artık Release kullanılıyor; tarama eşleştirmesi 30 ms'den 10 ms'ye indi.

**Birim testleri:** 49 test (`colcon test`):

- Harita mesafe alanı ve menzile bağlı tolerans.
- Anomali kaydı: doğrulama, aynı taramayı tek sayma, sonraki turda yeniden çekmeme, yaklaşınca yeniden çekme, hareketli nesne hız sınırı, duran nesnenin üstündeki sahte hareket.
- Tarama eşleştirme: 0,25 m / 3° kaydırılmış konumu geri bulma (raf direkleri haritada kalır), yeni nesnenin eşleştirmeyi bozmaması, doğru konumu koruma, kaybolmuş robotu tanıma.
- Başlatma dosyası: kilitlenmeli tf2 sürümünün algılanması.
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
- **Route:** a 17-point loop (~57 m as planned) whose legs were all planned offline with the robot's Hybrid-A* planner.
- **Anomaly rule:** each scan is first fitted to the map within ±0.4 m and ±4.6° of the AMCL pose (`ScanMatcher`); AMCL's 0.2 m / 3° error moves a shelf post 4 m away by as much as the tolerance. If under 60% of the scan fits even then, the robot is lost and nothing is judged. Then at least 60% of a cluster's points must lie more than 0.30 m + 4% of the range from the map. "Moving" also needs a LiDAR speed above 0.22 m/s; camera motion alone is not enough, and a "moving" sighting on a known standing anomaly counts for that anomaly.
- **Registry:** a candidate is confirmed after 3 scans and remembered by map position (0.8 m), so an object is photographed once rather than every scan or lap. It is photographed again when the robot is 40% closer, or optionally every `rephoto_after_sec`.
- **Output:** `~/factory_security_snapshots/<session>/anomaly_###_<kind>_<n>.jpg` plus `anomalies.jsonl`, with the same JSON published on `/security/anomaly`, and RViz markers on `/security/anomaly_markers`.
- **Run:** `ros2 launch factory_security_robot simulation.launch.py test_objects:=true`, then `ros2 launch factory_security_robot patrol.launch.py`.
- **End-to-end check:** 33 minutes headless (1990 s sim time) with `test_objects:=true`, on a lightly loaded machine.
  - **Full laps:** 572 m driven and 169 waypoints reached with none skipped: 9 full laps, and the 10th had started. The robot never got stuck; RPP saw an obstacle ahead 12 times and recovered on its own each time.
  - **Photos:** all 4 test objects found. 8 photos in all, each object again only when the robot was much closer, not once per lap. Logged positions 0.15–0.29 m from the true ones.
  - **False alarms:** none.
  - **Localisation:** AMCL error median 0.05 m, p95 0.09 m, max 0.15 m.
  - **Limits:** one long simulated run. The moving-object rule is covered by unit tests only (no walking model in the world). A real robot needs its odometry noise (AMCL alphas) measured.
- **Bugs fixed along the way:**
  - The robot crept forward with no command (unstable 50 Hz wheel-speed PID; P 150 → 1).
  - `map:=` never reached map_server (missing `map_server.yaml_filename` key).
  - 8 of the old 44 waypoints were inside shelves.
  - AMCL jumped to the look-alike aisle (odometry alphas 0.2 → 0.05; on the same recorded drive: max error 9.6 m → 0.17 m).
  - The map put the pallet jack where its `<model>` says, but Gazebo uses the saved `<state>` pose (1.9 m and 90° apart).
  - Shelf posts 6 m away were flagged after a 0.5 m localisation slip (objects are now judged within 4.5 m).
  - A rejected goal counted as a lap.
  - Full laps froze within minutes: thread stacks taken at the freeze showed the tf2 ABBA deadlock between `Buffer::waitForTransform` and `BufferCore::testTransformableRequests` in AMCL and the costmaps, fixed in tf2 0.25.24. `package.xml` requires it and `patrol.launch.py` warns with the upgrade command.
  - Shelf posts were still flagged: with the robot at its true pose the map matched the LiDAR exactly, so the cause was AMCL error; the detector now fits each scan to the map.
  - A second record and a false "moving" alarm for the box (fixed by the same fit and by counting motion on a standing anomaly for that anomaly).
  - Spin is useless for an Ackermann robot and always timed out; `behavior_trees/navigate_ackermann.xml` clears costmaps, waits and backs off slowly instead.
  - Stuck in the bin/shelf gap and at a shelf corner: the path is now on the gap's centre line, and the Nav2 footprint is the real outline + 2 cm (it was 15 cm too long, so a pose a few cm from a corner counted as a collision and the planner and BackUp both refused to move).
  - AMCL: 180 beams, updates every 0.1 m / 0.1 rad, odometry noise 0.02 (recorded drive: max error 0.12 → 0.07 m).
  - The package built unoptimised; it now defaults to Release (scan fit 30 → 10 ms).

---


## Üçüncü taraf varlıklar / Third-party assets

| Varlık / Asset | Kaynak / Source | Lisans / License |
| --- | --- | --- |
| Depo modelleri (raf, zemin, duvar…) / warehouse models | [aws-robotics/aws-robomaker-small-warehouse-world](https://github.com/aws-robotics/aws-robomaker-small-warehouse-world), apt/rosdep ile kurulur | MIT-0 |

Robot modeli, kod ve yapılandırma bu depoya özgüdür; depo yalnızca AWS depo modellerini harici paket olarak kullanır. / The robot model, code and configuration are this repository's own; only the AWS warehouse models come from an external package.
