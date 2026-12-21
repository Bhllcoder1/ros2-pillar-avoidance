# ROS 2 + Gazebo: Sütunların Arasından Kaçınan Robot

ROS 2 Jazzy ve Gazebo Sim 8 ile yapılmış bir engel kaçınma denemesi. Robot, lidar verisine bakarak sütunların
arasından dolanıp hedefe gidiyor. Projede iki ayrı parça var:

1. **Nokta sürü simülasyonu** (`swarm_node`): 300 robot, boids + sütun kaçınma. Gazebo kullanmıyor, saf ROS 2 düğümü.
2. **Gazebo'da tek robot** (`avoid_node`): kamerası ve lidarı olan diferansiyel sürüşlü robot, 3 boyutlu dünyada
   sütunlar arasından geçiyor. Kamera ve lidar `ros_gz_bridge` ile ROS 2'ye geliyor.

## Nasıl çalışıyor

- `gz/make_world.py` dünyayı (SDF) üretir: sütunlar, çevre duvarları, hedef işareti, robot. Şu anki düzen:
  robot bir dairenin merkezinde, 18 sütun altıgen dizilimde çevresinde, sütunlar arası yüzey aralığı 0,70 m
  (robotun tekerlek açıklığı yaklaşık 0,44 m).
- `src/swarm_sim/swarm_sim/avoid_node.py`: `/scan` (lidar) ve `/odom` ile çalışan boşluk bulma ("follow-the-gap")
  planlayıcısı. Görüş mesafesi bilerek kısa (1,7 m), böylece robot haritayı bilmiyormuş gibi sütuna yaklaşınca yön
  değiştirir. Sıkışma tespiti, geri çıkma, süre / yol / alan sınırı var. `/goal` (`geometry_msgs/Point`) gelene kadar
  bekler.
- `src/swarm_sim/swarm_sim/swarm_node.py`: 300 robotluk nokta sürü, `/swarm/poses`, `/swarm/markers`.
- `src/swarm_sim/swarm_sim/rosa_agent.py`: NASA JPL ROSA ajanıyla doğal dilde hedef verme için yazılmış kod.
  **Henüz çalıştırılıp denenmedi.**
- `rec_combo.py`: robotun kamerasını (sol) ve lidar üstten görünümünü (sağ) tek mp4'e kaydeder.

## Kurulum (sudo gerektirmez)

ROS 2 Jazzy, RoboStack ile micromamba üzerinden kuruldu:

```bash
mkdir -p bin && curl -sSL https://micro.mamba.pm/api/micromamba/linux-64/latest | tar -xj -C . bin/micromamba
export MAMBA_ROOT_PREFIX=$PWD/mamba
./bin/micromamba create -y -n ros_jazzy -c conda-forge -c robostack-jazzy \
  ros-jazzy-desktop ros-jazzy-ros-gz ros-jazzy-rqt-image-view python=3.11 numpy matplotlib ffmpeg \
  compilers colcon-common-extensions
eval "$(./bin/micromamba shell hook -s bash)" && micromamba activate ros_jazzy
pip install jpl-rosa langchain-ollama pillow
touch mamba/COLCON_IGNORE
colcon build --base-paths src          # --symlink-install yeni setuptools ile çalışmadı
```

## Çalıştırma

```bash
cd gz && python3 make_world.py && cd ..       # dünyayı üretir
sed 's/<render_engine>ogre2/<render_engine>ogre/; s|<max_step_size>0.004|<max_step_size>0.008|' gz/parkur.sdf > gz/parkur_ogre1.sdf
NOGUI=1 ./start_when_cool.sh                  # sıcaklık 65 °C altına inince başlatır, bekçiyi çalıştırır
./combo_run.sh                                # hedefi gönderir, kamera+lidar videosu kaydeder
./run_gazebo.sh stop                          # her şeyi durdurur
```

Robotu elle yönlendirmek için: `ros2 topic pub --once /goal geometry_msgs/msg/Point "{x: 12.7, y: 0.0}"`
(`ROS_DOMAIN_ID=43`, `GZ_PARTITION=t1`).

## Bilinen sınırlar

- **Ekran kartı çalışmıyor, çizim işlemciyle yapılıyor.** Geliştirme makinesinde NVIDIA sürücüsü yüklenmiyor
  (Secure Boot açık ve modül anahtarı kayıtlı değil gibi görünüyor, kernel kaydıyla doğrulanmadı). Bu yüzden Gazebo
  yazılım çizimiyle (`ogre`, 4 çekirdeğe sınırlı) çalışıyor, gölge ve kenar yumuşatma kapalı, ısı yüksek.
  `guard.sh` sıcaklık art arda 3 okumada 92 °C'yi geçerse simülasyonu durdurur.
- `ogre2` (EGL) ile Gazebo bu makinede çöktü, bu yüzden `ogre` motoru kullanılıyor.
- Aralık 0,40 m yapılınca robot fiziksel olarak geçemiyor (küme aşılmaz duvar gibi davranıyor), aralık 0,70 m.
- Robotun sütunlara temas edip etmediği ayrıca ölçülmedi, yalnızca kayıtlı videolara ve konum günlüklerine bakıldı.
- Süreler (`~8-9 sn` hareket) videodan hesaplandı, sayaçla ölçülmedi.
- 300 robotluk sürüde 40 sn'de 271 robot hedefe vardı, sütunlara çarpma sayısı 0 (sert kısıtlama öncesi sayıldı).

## Medya

`swarm.mp4` (nokta sürü), `robot_kamera_lidar.mp4` (Gazebo, robot kamerası + lidar), `tema_grid.png` (kamera kareleri).
