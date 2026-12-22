> ARŞİV (2026-12-04): entegrasyon yapıldı, bu belge artık geçerli değil. Güncel hali: `src/web/mobile_server/README.txt`, karar K28.

# mobile_server → agv_ws entegrasyonu

Kaynak: `~/mobile_server_node` · Hedef: `~/agv_ws/src/web/mobile_server` (`agv_console` ile aynı yer).
Paket: `mobile_server` (ament_cmake, Node >= 20). Önce `agv_ws` içindeki `CLAUDE.md`, `CONVENTIONS.md`, `ENVIRONMENT_RULES.md` okunmalı.

## Durum
| Ne | Durum |
|---|---|
| ROS'suz testler (`npm test`) | 29/29 geçti |
| Tablet + sahte ROS | önceki sürüm çalıştı (ses, görsel) |
| Teslim onayı ("KARGOYU ALDIM") | sunucu testli, Java derlendi; **tablette doğrulanmadı** |
| Döngülü müzik | sunucu testli, Java derlendi; **tablette doğrulanmadı** |
| Gerçek ROS (`rclnodejs`, agv_manager) | **hiç denenmedi** |
| colcon build | **denenmedi** |
| Nöral sesler | üretildi ve eklendi; dinlenip onaylanmadı |

## Dikkat edilecekler
1. **Port çakışması:** `agv_console` 8090 kullanıyor, `mobile_server` varsayılanı da 8090. `port:=8095` verin. Launch'ın `port` argümanı yaml'ı ezer, yalnız yaml'ı değiştirmek yetmez. Kalıcı çözüm: launch varsayılanı, `config/mobile_server.yaml`, `Settings.java` (`DEFAULT_ADDRESS` ve portsuz adrese eklenen 8090) ve belgeler. Tablette adres Geliştirici sayfasından girilir.
2. **Teslim onayı** yaml'da açık (`mission.confirm_pickup: true`). Eski APK'da onay düğmesi yok, varıştan sonra start 409 `pickup_pending` olur. Yeni APK yoksa `false` yapın.
3. **Hareket:** `mission/start` robotu sürer. Kimlik doğrulama yok; `/media/*` ve `/mission/pickup` de yerel ağa açık. İlk denemede güvenli alan, e-stop elde.
4. **`--symlink-install`:** Node bağları gerçek yola çözer. `Cannot find module` hatasında `npm install` kaynak klasörde de çalıştırılmalı.
5. `node_modules` ve `android_app` colcon için gerekmez; `node_modules` kopyalanmaz.

## Adımlar
```bash
rsync -a --exclude node_modules ~/mobile_server_node/ ~/agv_ws/src/web/mobile_server/
cd ~/agv_ws && source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select mobile_server
source install/setup.bash
(cd src/web/mobile_server && npm install && npm test)
(cd install/mobile_server/share/mobile_server && npm install)   # rclnodejs burada derlenir
cp -rn src/web/mobile_server/media ~/agv_ws/media
export ROS_DOMAIN_ID=42
ros2 launch mobile_server mobile_server.launch.py port:=8095 media:=false
```
İlk açılış `media:=false` ile: önce görev akışı doğrulanır, sonra medya açılır. Bringup'a eklenecekse `IncludeLaunchDescription` ile aynı argümanlar verilir.

Önce ROS'suz deneme: `mock:=1 port:=8095`.

## ROS arayüzü (yeni mesaj tipi yok)
| Ad | Tür |
|---|---|
| `navigate_to_pose` | `nav2_msgs/action/NavigateToPose` (istemci) |
| `/agv_manager/cancel`, `/agv_manager/acknowledge` | `std_srvs/srv/Trigger` (istemci) |
| `/agv_manager/state` | `agv_nav_msgs/msg/ManagerState` (transient_local) |
| `/amcl_pose` | `geometry_msgs/msg/PoseWithCovarianceStamped` |
| `/battery_state` | `sensor_msgs/msg/BatteryState` |

Noktalar: `~/agv_ws/maps/map_editor/maps/<harita>/waypoints.yaml` (salt okunur). `config/mobile_server.yaml` içinde `waypoints.active_map` boşsa ilk klasör seçilir; **doğru harita kimliğini yazın**.

## Gerçek robotta doğrulama
1. `curl localhost:8095/api/v1/health` → `ros_connected: true`
2. `/status` içinde `state` dolu; `/waypoints` doğru harita
3. Görev başlat, iptal et, varış, yardım onayı
4. `mission_result` ve `ManagerState` sırası: varışta `task_state` DONE geliyor mu (teslim onayı buna da bakar)
5. `media:=true` ile aynı akış

## Ayarlar ve belgeler
- Launch: `port`, `mock`, `config`, `media`, `voice`
- API: [API.md](API.md) · Genel: [README.txt](../README.txt) · Medya kuralları: [rules.yaml](../media/rules.yaml) · Android: [ENTEGRASYON.txt](../android_app/ENTEGRASYON.txt)
- Değişiklik gerekmeyen: Android tarafı porttan başka entegrasyona bağlı değil.

## Sesler
`media/files/ses/{erkek,kadin}/` altında her ses için 36 konuşma dosyası var. Varsayılan `kadin`; kalıcı seçim `launch/mobile_server.launch.py` başındaki `VOICE`, tek seferlik `voice:=erkek`.

Hedefe özel cümleler yalnız **test odaları** (`test/fixtures/rooms.yaml`) için üretildi. Gerçek harita için `tools/make_voices.py --waypoints <harita>/waypoints.yaml --out ~/agv_ws/media/files/ses` (kurulum betiğin başında; robot sürerken çalıştırmayın). Eksik hedefte genel cümle çalar. Ama aynı kimlikli bir test dosyası varsa o çalacağı için `ses/<ses>/gidis` ve `varis` klasörleri önce silinmeli.

Modeller: erkek Supertonic 3 (OpenRAIL-M), kadın seslen-tts "zeynep" (CC BY-SA 4.0); koşullar [LISANS.txt](../media/LISANS.txt), sesin yapay zekâ ürünü olduğu dinleyenlere belirtilmeli.
