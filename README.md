# SmartGuard · BIMU4101 Grup 12

Bu dal, vizedeki diferansiyel sürüşlü robotun gövdesini Gazebo ortamında kullanır. İlk oturumda SLAM Toolbox ile harita çıkarılır. İkinci oturumda AMCL konum tahmini yapar, Nav2 üç ardışık hedefi işler. Yeni kutu, harita kaydedildikten sonra eklenir.

![SDF geometrisinden üretilen kat planında başlangıç, üç hedef ve navigasyon deneyinin kırmızı kutusu](docs/gazebo_preview.png)

*Şekil 1. campus.sdf ve route.yaml verilerinden çizilen deney düzeni. Mavi halka başlangıcı, sayılar hedefleri gösterir. Bu çizim bir tasarım şemasıdır. Canlı deney kayıtları ve SLAM haritası ayrı üretilir.*

## Kurulum

Ubuntu 24.04 üzerinde ROS 2 Jazzy ve Gazebo Harmonic kullanılır. Bu yazılım yalnızca simülasyon içindir. Bağlantılı bir fiziksel robotla çalıştırmayın. Kurulum betiği yalnızca `grup12_final` paketini derler. Önceki `midterm_robot` başlatılmaz.

1. [ROS 2 Jazzy Desktop](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html) kurulu bir Ubuntu oturumunda depoyu alın. Farklı bir ROS dağıtımının ortamını yüklemeyin.

```bash
git clone --branch final-project --single-branch https://github.com/Aya-cyber6/ros_midterm_grup12.git Grup12_Final
cd Grup12_Final
```

2. İlk komut eksik Ubuntu paketlerini apt ile kurar ve projeyi derler. İkinci komut her prova için kullanılır. ZIP olarak indirdiyseniz `run.sh` dosyasının bulunduğu klasörde terminal açarak bu adımdan başlayın.

```bash
bash run.sh setup
bash run.sh demo
```

Başka bir simülasyon açık olmasın. Ekran kaydını başlatın. Prova, onay verdiğinizde bir dikdörtgen turu sürer. Alanı kontrol ettikten sonra kaydeder, ilk simülasyonu kapatır ve kayıtlı haritayla yeniden başlatır. AMCL deneyini yapar, istediğinizde kutuyu ekler ve üç hedefi sırayla gönderir. Ekran görüntüleri ve yedek video sizin ekran kaydınızdan alınır. Son ekranı kapatmadan aynı klasörde ikinci terminalde `bash run.sh tf` çalıştırın.

Sanal makinede siyah ekran, titreme veya grafik hatası varsa açık provayı Ctrl+C ile kapatın. Önce yazılımsal çizimi deneyin. İkinci seçenek Gazebo arayüzünü kapatır, RViz açık kalır. LiDAR için çalışan bir grafik altyapısı yine gerekir. Kutuyu Gazebo'da görüntülemek için arayüzlü çalıştırma kullanın.

```bash
LIBGL_ALWAYS_SOFTWARE=1 bash run.sh demo
G12_GUI=false LIBGL_ALWAYS_SOFTWARE=1 bash run.sh demo
```

## Ayrı ayrı çalıştırma

Prova yerine aşağıdaki adımlarla tek tek ilerleyebilirsiniz. İki terminali de bu klasörde açın. Komutları aynı anda topluca yapıştırmayın. A terminalinde açık simülasyon dururken B terminalinde işlemleri yapın. Bittiğinde A'da Ctrl+C kullanın. Haritalama kenarları görülemiyorsa düşük hızda elle gezin.

| Aşama | Terminal | Komut | Kontrol |
|---|---|---|---|
| 1 | A | `bash run.sh map` | Gazebo ve RViz açılır. İlk taramaya kadar map uyarısı görülebilir. |
| 2 | B | `bash run.sh check` | Saat, tarama, odometri, referans konum, harita ve TF |
| 3 | B | `bash run.sh tour` | Başlangıç noktasından dört köşe. Yalnızca kutu yokken. |
| 4 | B | `bash run.sh manual` | İsteğe bağlı elle sürüş. i ileri, j/l dönüş, k dur, Ctrl+C çıkış. |
| 5 | B | `bash run.sh save` | campus.pgm ve campus.yaml oluşmalı. Ardından A'da Ctrl+C. |
| 6 | A | `bash run.sh nav` | SLAM kapalı. Yeni dünya, kayıtlı harita, AMCL ve Nav2 açılır. |
| 7 | B | `bash run.sh wrong` | Başlangıçta hatalı tahmin ve tam tur dönüş. Son hata ve görüntüyü saklayın. |
| 8 | B | `bash run.sh reset` | Sadece gerekirse başlangıçta doğru tahmin verin. Müdahaleyi yazın. |
| 9 | B | `bash run.sh box` | İlk hedefin yoluna kırmızı kutu bir kez eklenir. |
| 10 | B | `bash run.sh goals` | Her eylem başarılı olunca sıradaki gönderilir. Hata olursa sıra durur. |
| 11 | B | `bash run.sh tf` | rqt_tf_tree ekranını alın. Gerekirse Refresh kullanın. |
| 12 | B | `bash run.sh summary` | Son deney özetleri ve zamanları. |

Haritanız eksikse yeni bir haritalama oturumunda turu tekrarlayın. Kayıt aracı önceki haritayı evidence altında yedekler. Daha önce kaydedilen haritayla hızlı sunum için `bash run.sh nav` yeterli. Canlı sunumda haritalama aşamasını da gösterin.

### Standart ROS komutları

Haritayı kaydettikten sonra ana klasörde `bash run.sh build` çalıştırın. Bu işlem kaynak haritayı pakete kopyalar. Sarmalayıcı komutlar kaynak haritayı doğrudan kullandığı için yeniden derlemeden de nav açabilir. Doğrudan ROS kullanırsanız her yeni terminalde aynı ortam değişkenlerini ayarlayın. Aşağıdaki iki launch komutunu ayrı zamanlarda çalıştırın.

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=12
export GZ_PARTITION="grup12_$(id -u)"
ros2 launch grup12_final mapping.launch.py
# İlk oturumu kapatıp kaydedilmiş harita ile devam edin.
ros2 launch grup12_final navigation.launch.py
```

Her iki launch için de `gui:=false` ve `rviz:=false` seçenekleri vardır. Harita başka yerdeyse ikinci launch'a `map:=/tam/yol/campus.yaml` verin. src/grup12_final altındaki kod, rota veya yapılandırma değişirse yeniden derleyin. Robot, ağ bağlantısı gerektiren dış modellere ihtiyaç duymadan campus.sdf içinde oluşturulur.

## Sistemin yapısı ve seçimler

- SLAM Toolbox, tekerlek odometrisi ve 2B LiDAR ile taramaları eşleştirir. İlk modda /map ve map → odom dönüşümünü yayımlar. 5 cm çözünürlük 60 cm kutuyu yaklaşık 12 hücreye karşılık getirir.
- İkinci modda map_server haritayı yükler, AMCL aynı dönüşümü sağlar. Kayıtlı haritada yeniden SLAM çalıştırılmaz. AMCL parçacıkları yanlış başlangıç tahmininin etkisini gözlemlemeye uygundur.
- NavFn, A* ile genel yolu seçer. Bilinmeyen alanlardan geçiş kapalıdır. DWB diferansiyel sürüşe uygun ileri ve açısal hızları örnekler. İki maliyet haritası da LiDAR verisiyle güncellenir. Dinamik engele tepki sırasında genel rota da değişebilir.
- Önceki gövde 40 × 30 × 10 cm ve 5 kg. Tekerlek yarıçapı 10 cm, tekerlek merkezleri arası 35 cm. Referans aksın izdüşümüne taşındı. LiDAR yüksekliği 26 cm. Kamera ve sonar yükü kaldırıldı. Eski engelden kaçış kontrolcüsü başlatılmaz.
- Lokal harita odom üzerinde 5 × 5 m, global harita map üzerinde. Yarıçap 0,36 m, ek pay 0,01 m, enflasyon yarıçapı 0,67 m. DWB üst sınırları 0,32 m/s ve 1 rad/s. Haritalama turunda 0,26 m/s ve 0,54 rad/s.
- Gazebo DiffDrive odom → base_link dönüşümünü sağlar. robot_state_publisher base_link altındaki LiDAR, caster ve tekerlekleri yayımlar. Tüm sistem düğümlerinde simülasyon saati kullanılır. /truth_tf, ROS TF ağına bağlanmaz.

| Konu | ROS 2 türü | Kullanım |
|---|---|---|
| /clock | rosgraph_msgs/msg/Clock | Simülasyon saati |
| /scan | sensor_msgs/msg/LaserScan | 10 Hz, 360 ışın, 0,1–10 m |
| /odom | nav_msgs/msg/Odometry | Tekerlek odometrisi |
| /cmd_vel | geometry_msgs/msg/Twist | Gazebo sürüş komutu |
| /joint_states | sensor_msgs/msg/JointState | Tekerlek eklemleri |
| /tf ve /tf_static | tf2_msgs/msg/TFMessage | Dinamik ve sabit dönüşümler |
| /map | nav_msgs/msg/OccupancyGrid | Haritalama veya map_server |
| /initialpose ve /amcl_pose | geometry_msgs/msg/PoseWithCovarianceStamped | Başlangıç tahmini ve sonuç |
| /particle_cloud | nav2_msgs/msg/ParticleCloud | Olası konumlar |
| /plan ve /local_plan | nav_msgs/msg/Path | NavFn ve DWB |
| /global_costmap/costmap ve /local_costmap/costmap | nav_msgs/msg/OccupancyGrid | Maliyet haritaları |
| /truth | nav_msgs/msg/Odometry | Sadece Gazebo referans ölçümü |

/navigate_to_pose bir nav2_msgs/action/NavigateToPose eylemidir. RViz'de 2D Goal Pose ile elle hedef de seçilebilir. Elle ve otomatik komutları aynı anda vermeyin.

## Deney ve hata ayıklama

Kayıtlı harita ile dünya başlangıçta aynı orijini ve yönü paylaşır. Konum karşılaştırması bu varsayıma bağlıdır. Başka harita kullanırsanız dönüşümü doğrulayın. /truth yalnızca kayıt için okunur. Yanlış başlangıcın girilen değeri (0,55 m, 0,32 m, 0,22 rad). Ölçülen sonuçlar farklıdır. Öğrenci grubu için çalışma eşiği 0,25 m ve 0,30 rad. Bu iki değer dersin notlandırma koşulu değildir. Son durağan örnekleri inceleyin. AMCL ve /truth damgaları farklı olabileceği için hareket sırasındaki anlık farklar yaklaşık değerlerdir.

Hedefler metre ve radyan cinsinden (5,80, 0,00, π/2), (5,80, 3,55, π), (0,00, 3,55, −π/2). Yeni kutunun merkezi (2,85 m, 0,10 m). En küçük disk payı yalnızca geometrik göstergedir. Kutunun gerçekten eklendiğini, fiziksel teması ve yerel rotayı video ile kontrol edin.

- `bash run.sh doctor` kurulu ortamı kontrol eder. `bash run.sh topics` açık oturumdaki verileri gösterir. Çıktıyı ve evidence/session_... altındaki son günlüğü saklayın.
- /scan boşsa Gazebo oynatmada olmalı. Ekran sürücüsünü ve yazılımsal çizim seçeneğini kontrol edin. `bash run.sh map` ile günlükleri doğrudan görebilirsiniz.
- Hedefe gidilemiyorsa ilk olarak haritada beyaz serbest geçiş, kırmızı taramalarla duvarların örtüşmesi ve TF zincirini kontrol edin. Hatalı başlangıç deneyini robot hareket ettikten sonra tekrarlamak için nav oturumunu yeniden açın.
- `bash run.sh test` ROS olmadan Python 3 ve PyYAML ile dosyaları, hedef erişimini ve basit hareketi denetler. Bu testler Gazebo ve colcon çalıştırmaz. Gerçek test için iki modun tamamını çalıştırın.
- `bash run.sh audit` eksik kanıt dosyalarını listeler. Örnek isimler evidence/README.md içindedir.

## Kaynaklar

[Grubun vize modeli](https://github.com/Aya-cyber6/ros_midterm_grup12/tree/mustafa-robot-duzeltme), [Gazebo ve ROS](https://gazebosim.org/docs/harmonic/ros_installation/), [ROS–Gazebo köprüsü](https://github.com/gazebosim/ros_gz/tree/jazzy/ros_gz_bridge), [SLAM Toolbox](https://github.com/SteveMacenski/slam_toolbox/tree/jazzy), [Nav2 Jazzy parametreleri](https://github.com/ros-navigation/navigation2/tree/jazzy/nav2_bringup/params), [AMCL](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/others/configuring_amcl/), [DWB](https://github.com/ros-navigation/navigation2/tree/jazzy/nav2_dwb_controller).

## Kayıtlar ve tekrar üretme

- Kaydedilen `campus.pgm` ve `campus.yaml` dosyaları birlikte `src/grup12_final/maps/` altında bulunmalıdır. Dosyalar henüz yoksa önce haritalama turu yapın. Derleme dizinini yenilemek için kayıttan sonra `bash run.sh build` çalıştırın.
- `bash run.sh collect` kayıtları yalnızca yerel bir ZIP dosyasında toplar. `bash run.sh audit` kayıtların varlığını ve bazı temel durumları kontrol eder. Gerçek araç hareketi ile olası çarpışma için RViz ve Gazebo kaydını inceleyin.
- Deney fotoğraflarının listesi [evidence/README.md](evidence/README.md) içinde bulunur. Kişisel raporlar, katkı bilgileri ve görüntüler bu depoya dahil edilmez. `bash run.sh report` yalnızca grubun özel Word taslağı `docs/Grup12_Rapor_Taslak.docx` konumuna eklenmişse kullanılabilir.
- Özellikle yeni bir denemede harita, günlükler ve zaman damgalarının aynı oturuma ait olduğundan emin olun.
