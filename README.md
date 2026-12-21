# ROS 2 + Gazebo: Sütunların Arasından Kaçınan Robot

ROS 2 Jazzy ve Gazebo Sim 8 ile yapılmış bir engel kaçınma çalışması. Lidar verisine bakan bir robot, birbirine yakın
dizilmiş sütunların arasından dolanıp hedefe gidiyor. Depoda iki ayrı simülasyon var:

| | Ne | Gazebo | Robot sayısı |
|---|---|---|---|
| **Sürü** | boids + sütun kaçınma, saf ROS 2 düğümü | hayır | 300 |
| **Gazebo robotu** | kamera + lidar, lidar tabanlı planlayıcı | evet | 1 |

![Sürü](swarm.png)
![Robot kamerası](tema_grid.png)

> Videolar: [`swarm.mp4`](swarm.mp4) (sürü), [`robot_kamera_lidar.mp4`](robot_kamera_lidar.mp4) (solda robotun kamerası,
> sağda lidar üstten görünüm).

---

## 1. Mimari

```
                    /goal (geometry_msgs/Point)
                         │
  ┌──────────────────────▼──────────────┐   /cmd_vel   ┌────────────────────────────┐
  │ avoid_node (ROS 2, Python)          ├─────────────►│ ros_gz_bridge              │
  │  lidar → boşluk bulma planlayıcısı  │◄─────────────┤ (parameter_bridge)         │
  └──────▲──────────────────────────────┘  /scan /odom └─────────▲───────┬──────────┘
         │ /avoid/status (JSON)                         gz transport│       │
                                                        ┌──────────┴───────▼──────────┐
                                                        │ Gazebo Sim 8 (gz sim -s)    │
                                                        │  dünya "parkur" + robot0    │
                                                        └─────────────────────────────┘
```

### ROS 2 tarafı

| Düğüm | Dosya | Görev |
|---|---|---|
| `avoid_node` | `src/swarm_sim/swarm_sim/avoid_node.py` | Gazebo robotunun beyni: `/scan` + `/odom` → `/cmd_vel` |
| `swarm_node` | `src/swarm_sim/swarm_sim/swarm_node.py` | 300 robotluk nokta sürü simülasyonu |
| `record` | `src/swarm_sim/swarm_sim/record.py` | Sürü topic'lerini dinleyip mp4/png üretir (RViz gerekmez) |
| `rosa_agent` | `src/swarm_sim/swarm_sim/rosa_agent.py` | NASA JPL [ROSA](https://github.com/nasa-jpl/rosa) ile doğal dilde hedef verme. **Yazıldı, henüz çalıştırılıp denenmedi.** |

**Topic'ler**

| Topic | Tip | Yön | Açıklama |
|---|---|---|---|
| `/goal` | `geometry_msgs/Point` | → `avoid_node` | Hedef (x, y). Alan sınırına kırpılır. Gelene kadar robot beklemede |
| `/cmd_vel` | `geometry_msgs/Twist` | `avoid_node` → Gazebo | Doğrusal ve açısal hız |
| `/scan` | `sensor_msgs/LaserScan` | Gazebo → ROS | Lidar |
| `/odom` | `nav_msgs/Odometry` | Gazebo → ROS | Tekerlek odometrisi (başlangıç noktası 0,0) |
| `/camera` | `sensor_msgs/Image` | Gazebo → ROS | Robot kamerası (rgb8) |
| `/avoid/status` | `std_msgs/String` (JSON) | `avoid_node` → | `durum`, `konum`, `hedef`, `hedefe_mesafe`, `not` |
| `/swarm/poses` | `geometry_msgs/PoseArray` | `swarm_node` → | Sürü konumları ve yönleri |
| `/swarm/markers` | `visualization_msgs/MarkerArray` | `swarm_node` → | RViz için `SPHERE_LIST`, hıza göre renkli |
| `/swarm/pillars` | `visualization_msgs/MarkerArray` | `swarm_node` → | Sütunlar (latched / `TRANSIENT_LOCAL`) |
| `/swarm/stats` | `std_msgs/String` (JSON) | `swarm_node` → | Varan robot sayısı, sütun teması, en küçük mesafe |

`avoid_node` parametreleri: `start_x`, `start_y` (odometri 0,0'dan başladığı için robotun dünyadaki başlangıç konumu
buradan eklenir; `run_gazebo.sh` bunu `gz/spawn.txt`'ten okuyup verir).

### Kaçınma algoritması (`avoid_node`)

Boşluk bulma ("follow-the-gap") yaklaşımı, her lidar taramasında:

1. Robotun önünde −100°…+100° arasında 4° aralıklı **aday yönler** üretilir.
2. Menzil içindeki (`LOOK` = 1,7 m) her lidar ışını, kendi mesafesinde robotun payını (`ROBOT_R` = 0,27 m) kapsayan
   bir açıyı (`asin(ROBOT_R / r)`) **kapalı** işaretler.
3. Her aday için maliyet: hedef yönünden sapma + önceki yönden sapma (0,4×, titremeyi azaltır) + kapalıysa ceza.
   1 m'den kısa ve kapalı olanlar elenir. En düşük maliyetli yön seçilir.
4. Açısal hız `2,2 × yön` (±`WMAX`), doğrusal hız `VMAX × cos²(yön) × min(1, ön_boşluk/1 m)`.
   `VMAX` = 1,3 m/s, `WMAX` = 2,0 rad/s.

Görüş mesafesi **bilerek kısa**: robot sütuna doğru gider, yaklaşınca yön değiştirir; haritayı biliyormuş gibi
önceden kaçmaz.

**Güvenlik sınırları:** 6 sn'de 0,3 m'den az ilerlerse "sıkıştı" sayar, 2 sn geri gidip dönerek daha açık tarafa
8 sn boyunca dolanır. Görev süresi (150 sn), toplam yol (80 m), sıkışma sayısı (9) ve alan (`BOUNDS`) aşılırsa durur;
hedefe varmış (<0,7 m) robota bu sınırlar uygulanmaz.

---

## 2. Gazebo tarafı

Dünya, `gz/make_world.py` ile **üretilir** (elle SDF yazılmaz): `parkur.sdf` (ogre2) ve `parkur_ogre1.sdf` (ogre,
fizik adımı 0,008 s). Üretici ayrıca `spawn.txt` ve `goal.txt` yazar.

**Şu anki düzen:** robot bir dairenin (yarıçap 3,2 m) tam merkezinde; 18 sütun (yarıçap 0,25 m, yüksekliği 2 m)
altıgen dizilimde çevresinde, sütunlar arası yüzey aralığı **0,70 m**; robota en yakın sütun yüzeyi 0,95 m. Dairenin 1,5 m
dışında yeşil hedef halkası. Çevrede 4 duvar. Parametreler `make_world.py` başındaki `CX, CY, R_C, PR, GAP`.

**Robot (`robot0`)** — diferansiyel sürüşlü:

| Parça | Değer |
|---|---|
| Gövde | 0,50 × 0,30 × 0,12 m kutu, 5 kg |
| Tekerlekler | yarıçap 0,15 m, aks açıklığı 0,38 m (dış genişlik ≈ 0,44 m), arkada sürtünmesiz bilye |
| Kamera | 960 × 540, 10 Hz, yatay görüş açısı 1,57 rad (90°), yakın/uzak 0,05 / 40 m |
| Lidar (`gpu_lidar`) | 180 ışın, ±π (360°), menzil 0,1–12 m, 5 Hz |
| Sürüş | `gz-sim-diff-drive-system` (`/cmd_vel` → `/odom`) |

**Dünya eklentileri:** Physics (ODE), Sensors, UserCommands, SceneBroadcaster. Gölgeler kapalı (hız için).

**ROS ↔ Gazebo köprüsü** (`ros_gz_bridge parameter_bridge`):

```
/cmd_vel  geometry_msgs/msg/Twist     ] gz.msgs.Twist      (ROS → Gazebo)
/odom     nav_msgs/msg/Odometry       [ gz.msgs.Odometry   (Gazebo → ROS)
/scan     sensor_msgs/msg/LaserScan   [ gz.msgs.LaserScan
/camera   sensor_msgs/msg/Image       [ gz.msgs.Image
```

---

## 3. Kurulum (sudo gerektirmez)

ROS 2 Jazzy ve Gazebo, RoboStack ile micromamba üzerinden kullanıcı alanına kuruldu (Ubuntu 24.04):

```bash
mkdir -p bin && curl -sSL https://micro.mamba.pm/api/micromamba/linux-64/latest | tar -xj -C . bin/micromamba
export MAMBA_ROOT_PREFIX=$PWD/mamba
./bin/micromamba create -y -n ros_jazzy -c conda-forge -c robostack-jazzy \
  ros-jazzy-desktop ros-jazzy-ros-gz ros-jazzy-rqt-image-view python=3.11 numpy matplotlib ffmpeg \
  compilers colcon-common-extensions
eval "$(./bin/micromamba shell hook -s bash)" && micromamba activate ros_jazzy
pip install jpl-rosa langchain-ollama pillow
touch mamba/COLCON_IGNORE               # colcon conda klasörünü taramasın
colcon build --base-paths src           # --symlink-install yeni setuptools ile çalışmadı
```

## 4. Çalıştırma

```bash
cd gz && python3 make_world.py && cd ..          # dünyayı üretir (spawn.txt, goal.txt dahil)
sed 's/<render_engine>ogre2/<render_engine>ogre/; s|<max_step_size>0.004|<max_step_size>0.008|' \
    gz/parkur.sdf > gz/parkur_ogre1.sdf
NOGUI=1 ./start_when_cool.sh                     # sıcaklık < 65 °C olunca başlatır + sıcaklık bekçisi
./combo_run.sh                                   # hedefi gönderir, kamera + lidar videosu kaydeder
./run_gazebo.sh stop                             # her şeyi durdurur
```

Elle hedef vermek için (`ROS_DOMAIN_ID=43`, `GZ_PARTITION=t1`):

```bash
ros2 topic pub --once /goal geometry_msgs/msg/Point "{x: 12.7, y: 0.0}"
ros2 topic echo /avoid/status
```

Sürü simülasyonu: `ros2 run swarm_sim swarm_node --ros-args -p n:=300`, kayıt için `ros2 run swarm_sim record out.mp4 40`.

---

## 5. Bilinen sınırlar ve sorun giderme

- **Ekran kartı çalışmıyor, çizim işlemciyle yapılıyor.** Geliştirme makinesinde NVIDIA sürücüsü yüklenmiyor (Secure Boot
  açık ve DKMS modül imza anahtarı kayıtlı değil gibi görünüyor; kernel kaydıyla doğrulanmadı). Gazebo yazılım çizimiyle
  (`ogre`, 4 çekirdeğe sınırlı, düşük öncelik) çalışıyor: gölge ve kenar yumuşatma kapalı, ısı yüksek.
  `guard.sh`, sıcaklık art arda 3 okumada 92 °C'yi geçerse simülasyonu durdurur. Sensörlerde tek örneklik sıçramalar
  görüldüğü için tek okumada durdurmaz.
- **`ogre2` + EGL çöktü** (segfault); bu yüzden `ogre` motoru kullanılıyor.
- **0,40 m aralıkta robot geçemez** (dış genişlik ≈ 0,44 m), küme aşılmaz duvar gibi davranır. Bu yüzden aralık 0,70 m.
- **Robotun sütuna temas edip etmediği ölçülmedi**; yalnızca kayıtlı videolara ve konum günlüklerine bakıldı.
- **Süreler** (hedefe ~8–9 sn) videonun uzunluğundan hesaplandı, sayaçla ölçülmedi.
- Sürü: 40 sn'de 271 / 300 robot hedefe vardı, sütun teması 0 (sert kısıtlama uygulanmadan önce sayıldı).
- `pkill -f` ile süreç kapatırken desen kendi kabuğunun komut satırıyla eşleşip kabuğu öldürebilir.
- Wayland altında Gazebo penceresinin ekran görüntüsü siyah çıkıyor; bu yüzden kamera kayıtları topic'ten alınıyor.
- RViz2 yapılandırması (`swarm.rviz`) mevcut ama sürü için canlı RViz görüntüsü doğrulanmadı.
