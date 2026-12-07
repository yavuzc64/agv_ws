# wheel_odom hata raporu (8 Aralık 2026)

**BLUF:** Harita değiştirildikten sonra robot hareket etmedi. Hız komutları (`/cmd_vel`) `roboteq_driver`'a ulaşmadı; sürücü ise teker verisini eski düğümlere göndermeyi sürdürdü. En güçlü açıklama, sürücünün dinlediği Fast DDS paylaşımlı bellek portunun silinip yeniden oluşturulmasıdır. Port, navigasyonun kapatıldığı milisaniyede yeniden oluşturulmuş; hangi sürecin ve neden sildiği kanıtlanmadı. Hiçbir düzeltme uygulanmadı.

## Kayıtta olanlar

- Bag: `test_logs/route_faz1saha_20261208_000949` (80 s, 00:09:51 sonrası). `/wheel_odom` hiç yok; `/cmd_vel` dönüşte 0,6 rad/s; `/wheel_odom/adaptive` hep sıfır; monitör serbest; jiroskop en çok 0,012 rad/s.

## Zaman çizgisi (yerel saat)

| Saat | Olay |
|---|---|
| 23:34 | Sistem başladı (sürücü pid 66071) |
| 00:05:50 | Asansör görevi bitti; sürücünün son `cmd_vel timeout` uyarısı |
| 00:06:06.475 | Harita değişimi: navigasyon ve detour launch'larına SIGINT (`launch.log`) |
| 00:06:06.476 | `/dev/shm/fastrtps_port7006` (sürücünün dinlediği port) yeniden oluşturuldu |
| 00:06:16 | Kapanmayan detour `planner_server` SIGKILL ile öldürüldü |
| 00:06:11 - 00:06:25 | Navigasyon yeni haritayla (`zemin`) başladı |
| 00:06:29 sonrası | Dört hedefin hepsi "köşe kilidi" ile başarısız; tekerler dönmedi |

## Okurken dikkat

- `fastrtps_port17919` 00:15:39'da yeniden yazıldı; bu, inceleme sırasındaki ROS sorgularımdan olabilir. `port7006` (00:06:06) incelemeden öncedir.
- Aşağıdaki ROS sorguları yeni bir katılımcıyla yapıldı; sürücüyü görememeleri hatanın kendisidir.

## Tekrarlarsa

Sistemi kapatmadan önce bu bölümlerin aynısını alın; özellikle "süreç başına port durumu".

## Öneriler (onay bekliyor)

1. `FASTDDS_BUILTIN_TRANSPORTS=UDPv4` ile paylaşımlı belleği kapatmak (işlemci yükü ölçülmeli).
2. Dönüş komutu varken teker hiç dönmüyorsa yöneticinin bunu bildirmesi.

## Ham veriler

### Anlık görüntü zamanı

```text
2026-12-08 00:18:25 +0300  epoch 1796678305
 00:18:25 up  4:14,  9 users,  load average: 10.73, 14.12, 14.69
               total        used        free      shared  buff/cache   available
Mem:           7.6Gi       3.8Gi       1.2Gi        46Mi       2.9Gi       3.8Gi
Swap:          4.0Gi        66Mi       3.9Gi
```

### Fast DDS paylaşımlı bellek: süreç başına port durumu

```text
pid    ad                               eski/silinmiş eşlenen dosyalar (eşlenen inode -> şimdiki inode)
27052  /usr/bin/python3 -c from ros2cli.daemon.daemonize dinlenen=port31413,port7002  bozuk: fastrtps_port7036 16399->yok
31993  /usr/bin/python3 -c from ros2cli.daemon.daemonize dinlenen=port17917,port7004  bozuk: yok
58244  scan_body_filter                 dinlenen=port30411,port7000  bozuk: yok
65973  agv_manager                      dinlenen=port17913,port7003  bozuk: yok
66068  camera                           dinlenen=port17923,port7007  bozuk: yok
66071  roboteq_driver                   dinlenen=port17919,port7006  bozuk: fastrtps_port17919 35435->260061 [KENDI DINLEDIGI PORT]; fastrtps_port7006 35450->62811 [KENDI DINLEDIGI PORT]
66072  udp_teleop                       dinlenen=port17967,port7030  bozuk: yok
66073  twist_mux                        dinlenen=port17921,port7008  bozuk: yok
66074  plc_driver                       dinlenen=port17965,port7029  bozuk: yok
66075  gamepad_udp_sender               dinlenen=port17963,port7028  bozuk: yok
66132  urg_node                         dinlenen=port17927,port7010  bozuk: yok
66133  scan_body_filter                 dinlenen=port17925,port7009  bozuk: yok
66192  blisher --ros-args --params-file /tmp/launch_params_war0uex4 dinlenen=port17939,port7017  bozuk: yok
66244  slip_gate                        dinlenen=port17969,port7031  bozuk: fastrtps_port17919 260035->260061
66245  imu_preprocess                   dinlenen=port17971,port7033  bozuk: fastrtps_port17919 260038->260061
66246  ekf_filter_node                  dinlenen=port17957,port7025  bozuk: yok
66628  gv_ws/install/mobile_server/share/mobile_server/src/index.js dinlenen=port17911,port7001  bozuk: yok
66722  agv_console                      dinlenen=port17973,port7032  bozuk: yok
79171  map_server                       dinlenen=port17949,port7021  bozuk: yok
79172  amcl                             dinlenen=port17943,port7020  bozuk: yok
79173  planner_server                   dinlenen=port17933,port7013  bozuk: yok
79174  keepout_filter_mask_server       dinlenen=port17947,port7019  bozuk: yok
79175  keepout_costmap_filter_info_server dinlenen=port17959,port7027  bozuk: yok
79176  speed_filter_mask_server         dinlenen=port17951,port7022  bozuk: yok
79177  speed_costmap_filter_info_server dinlenen=port17931,port7012  bozuk: yok
79178  slow_cost_filter_info_server     dinlenen=port17961,port7024  bozuk: yok
79183  controller_server                dinlenen=port17929,port7011  bozuk: yok
79184  agv_collision_monitor            dinlenen=port17953,port7026  bozuk: yok
79187  agv_recovery                     dinlenen=port17945,port7015  bozuk: yok
79189  agv_motion_health                dinlenen=port17935,port7016  bozuk: yok
79190  lifecycle_manager_localization   dinlenen=port17941,port7018  bozuk: yok
79194  lifecycle_manager_navigation     dinlenen=port17955,port7023  bozuk: yok
79195  lifecycle_manager_filters        dinlenen=port17937,port7014  bozuk: yok
79456  detour_planner                   dinlenen=port17915,port7005  bozuk: yok
```

### /dev/shm (inode, değişme zamanı, boyut)

```text
   985 -rw-r--r-- 1 agv  agv   52400 2026-12-07_21:09:25.241389658 fastrtps_port17911
 40704 -rw-rw-r-- 1 agv  agv       0 2026-12-07_23:34:33.581855716 fastrtps_port17911_el
 35343 -rw-r--r-- 1 agv  agv   52400 2026-12-07_23:34:15.558912305 fastrtps_port17913
 35344 -rw-rw-r-- 1 agv  agv       0 2026-12-07_23:34:15.558912305 fastrtps_port17913_el
 73914 -rw-r--r-- 1 agv  agv   52400 2026-12-08_00:06:20.298330804 fastrtps_port17915
 73915 -rw-rw-r-- 1 agv  agv       0 2026-12-08_00:06:20.298330804 fastrtps_port17915_el
  1768 -rw-r--r-- 1 agv  agv   52400 2026-12-07_21:31:20.953718035 fastrtps_port17917
  1769 -rw-rw-r-- 1 agv  agv       0 2026-12-07_21:31:20.953718035 fastrtps_port17917_el
260061 -rw-r--r-- 1 agv  agv   52400 2026-12-08_00:18:25.032854323 fastrtps_port17919
 35436 -rw-rw-r-- 1 agv  agv       0 2026-12-07_23:34:17.933261203 fastrtps_port17919_el
  1840 -rw-r--r-- 1 agv  agv   52400 2026-12-07_21:31:22.967124408 fastrtps_port17921
 35462 -rw-rw-r-- 1 agv  agv       0 2026-12-07_23:34:18.066255925 fastrtps_port17921_el
 35467 -rw-r--r-- 1 agv  agv   52400 2026-12-07_23:34:18.106645716 fastrtps_port17923
 35468 -rw-rw-r-- 1 agv  agv       0 2026-12-07_23:34:18.106645716 fastrtps_port17923_el
  1928 -rw-r--r-- 1 agv  agv   52400 2026-12-07_21:31:23.288642038 fastrtps_port17925
 35549 -rw-rw-r-- 1 agv  agv       0 2026-12-07_23:34:18.410777360 fastrtps_port17925_el
 35585 -rw-r--r-- 1 agv  agv   52400 2026-12-07_23:34:18.429873683 fastrtps_port17927
 35586 -rw-rw-r-- 1 agv  agv       0 2026-12-07_23:34:18.429873683 fastrtps_port17927_el
  2080 -rw-r--r-- 1 agv  agv   52400 2026-12-07_21:31:23.800881758 fastrtps_port17929
 68553 -rw-rw-r-- 1 agv  agv       0 2026-12-08_00:06:12.545101759 fastrtps_port17929_el
 52889 -rw-r--r-- 1 agv  agv   52400 2026-12-07_23:46:18.185492652 fastrtps_port17931
 68569 -rw-rw-r-- 1 agv  agv       0 2026-12-08_00:06:12.558317015 fastrtps_port17931_el
  2167 -rw-r--r-- 1 agv  agv   52400 2026-12-07_21:31:24.023851919 fastrtps_port17933
 68711 -rw-rw-r-- 1 agv  agv       0 2026-12-08_00:06:12.651339015 fastrtps_port17933_el
  2175 -rw-r--r-- 1 agv  agv   52400 2026-12-07_21:31:24.050856922 fastrtps_port17935
 68739 -rw-rw-r-- 1 agv  agv       0 2026-12-08_00:06:12.673306488 fastrtps_port17935_el
 52986 -rw-r--r-- 1 agv  agv   52400 2026-12-07_23:46:18.306057542 fastrtps_port17937
 68803 -rw-rw-r-- 1 agv  agv       0 2026-12-08_00:06:12.703085410 fastrtps_port17937_el
  2225 -rw-r--r-- 1 agv  agv   52400 2026-12-07_21:31:24.074104935 fastrtps_port17939
 35989 -rw-rw-r-- 1 agv  agv       0 2026-12-07_23:34:19.363688051 fastrtps_port17939_el
  2277 -rw-r--r-- 1 agv  agv   52400 2026-12-07_21:31:24.120386971 fastrtps_port17941
 68815 -rw-rw-r-- 1 agv  agv       0 2026-12-08_00:06:12.728767877 fastrtps_port17941_el
  2448 -rw-r--r-- 1 agv  agv   52400 2026-12-07_21:31:24.195658194 fastrtps_port17943
 69015 -rw-rw-r-- 1 agv  agv       0 2026-12-08_00:06:12.872946213 fastrtps_port17943_el
 69041 -rw-r--r-- 1 agv  agv   52400 2026-12-08_00:06:12.898939144 fastrtps_port17945
 69042 -rw-rw-r-- 1 agv  agv       0 2026-12-08_00:06:12.898939144 fastrtps_port17945_el
 45784 -rw-r--r-- 1 agv  agv   52400 2026-12-07_23:36:03.161032959 fastrtps_port17947
 69095 -rw-rw-r-- 1 agv  agv       0 2026-12-08_00:06:12.941816168 fastrtps_port17947_el
 36045 -rw-r--r-- 1 agv  agv   52400 2026-12-07_23:34:19.471056616 fastrtps_port17949
 69231 -rw-rw-r-- 1 agv  agv       0 2026-12-08_00:06:13.017610924 fastrtps_port17949_el
 69327 -rw-r--r-- 1 agv  agv   52400 2026-12-08_00:06:13.071694672 fastrtps_port17951
 69328 -rw-rw-r-- 1 agv  agv       0 2026-12-08_00:06:13.071694672 fastrtps_port17951_el
 36110 -rw-r--r-- 1 agv  agv   52400 2026-12-07_23:34:19.534216437 fastrtps_port17953
 69334 -rw-rw-r-- 1 agv  agv       0 2026-12-08_00:06:13.075032567 fastrtps_port17953_el
 69374 -rw-r--r-- 1 agv  agv   52400 2026-12-08_00:06:13.100156777 fastrtps_port17955
 69375 -rw-rw-r-- 1 agv  agv       0 2026-12-08_00:06:13.100156777 fastrtps_port17955_el
 29230 -rw-r--r-- 1 agv  agv   52400 2026-12-07_22:55:06.132771536 fastrtps_port17957
 36629 -rw-rw-r-- 1 agv  agv       0 2026-12-07_23:34:19.737150536 fastrtps_port17957_el
 53700 -rw-r--r-- 1 agv  agv   52400 2026-12-07_23:46:18.937457202 fastrtps_port17959
 69413 -rw-rw-r-- 1 agv  agv       0 2026-12-08_00:06:13.118357554 fastrtps_port17959_el
 69430 -rw-r--r-- 1 agv  agv   52400 2026-12-08_00:06:13.121447035 fastrtps_port17961
 69431 -rw-rw-r-- 1 agv  agv       0 2026-12-08_00:06:13.121447035 fastrtps_port17961_el
  4913 -rw-r--r-- 1 agv  agv   52400 2026-12-07_21:31:26.528917239 fastrtps_port17963
 38954 -rw-rw-r-- 1 agv  agv       0 2026-12-07_23:34:22.506211467 fastrtps_port17963_el
  5376 -rw-r--r-- 1 agv  agv   52400 2026-12-07_21:31:27.481756070 fastrtps_port17965
 39149 -rw-rw-r-- 1 agv  agv       0 2026-12-07_23:34:22.739053979 fastrtps_port17965_el
  5682 -rw-r--r-- 1 agv  agv   52400 2026-12-07_21:31:28.156695296 fastrtps_port17967
 39278 -rw-rw-r-- 1 agv  agv       0 2026-12-07_23:34:22.948618857 fastrtps_port17967_el
  5981 -rw-r--r-- 1 agv  agv   52400 2026-12-07_21:31:28.651072329 fastrtps_port17969
 39961 -rw-rw-r-- 1 agv  agv       0 2026-12-07_23:34:25.656634117 fastrtps_port17969_el
  6183 -rw-r--r-- 1 agv  agv   52400 2026-12-07_21:31:29.424115290 fastrtps_port17971
 40208 -rw-rw-r-- 1 agv  agv       0 2026-12-07_23:34:26.577743302 fastrtps_port17971_el
  6820 -rw-r--r-- 1 agv  agv   52400 2026-12-07_21:31:40.383860936 fastrtps_port17973
 40992 -rw-rw-r-- 1 agv  agv       0 2026-12-07_23:34:40.429109260 fastrtps_port17973_el
 34410 -rw-r--r-- 1 agv  agv   52400 2026-12-07_23:13:55.667899754 fastrtps_port30411
 34411 -rw-rw-r-- 1 agv  agv       0 2026-12-07_23:13:55.667899754 fastrtps_port30411_el
 16041 -rw-r--r-- 1 agv  agv   52400 2026-12-07_22:43:19.820428585 fastrtps_port31411
   262 -rw-r--r-- 1 agv  agv   52400 2026-12-07_21:08:46.265808876 fastrtps_port31413
   263 -rw-rw-r-- 1 agv  agv       0 2026-12-07_21:08:46.265808876 fastrtps_port31413_el
 16124 -rw-r--r-- 1 agv  agv   52400 2026-12-07_22:43:19.922454373 fastrtps_port31415
 16132 -rw-r--r-- 1 agv  agv   52400 2026-12-07_22:43:19.937276508 fastrtps_port31417
   990 -rw-r--r-- 1 agv  agv   52400 2026-12-07_21:09:25.245767853 fastrtps_port7000
 34415 -rw-rw-r-- 1 agv  agv       0 2026-12-07_23:13:55.685803270 fastrtps_port7000_el
  7142 -rw-r--r-- 1 agv  agv   52400 2026-12-07_21:31:43.596923741 fastrtps_port7001
 40710 -rw-rw-r-- 1 agv  agv       0 2026-12-07_23:34:33.603482579 fastrtps_port7001_el
   271 -rw-r--r-- 1 agv  agv   52400 2026-12-07_21:08:46.270991475 fastrtps_port7002
   272 -rw-rw-r-- 1 agv  agv       0 2026-12-07_21:08:46.270991475 fastrtps_port7002_el
  1756 -rw-r--r-- 1 agv  agv   52400 2026-12-07_21:31:20.916249726 fastrtps_port7003
 35354 -rw-rw-r-- 1 agv  agv       0 2026-12-07_23:34:15.564555636 fastrtps_port7003_el
 41342 -rw-r--r-- 1 agv  agv   52400 2026-12-07_23:35:03.789818403 fastrtps_port7004
 41345 -rw-rw-r-- 1 agv  agv       0 2026-12-07_23:35:03.789870918 fastrtps_port7004_el
 73934 -rw-r--r-- 1 agv  agv   52400 2026-12-08_00:06:20.321253912 fastrtps_port7005
 73935 -rw-rw-r-- 1 agv  agv       0 2026-12-08_00:06:20.321253912 fastrtps_port7005_el
 62811 -rw-r--r-- 1 agv  agv   52400 2026-12-08_00:06:06.476469487 fastrtps_port7006
 35451 -rw-rw-r-- 1 agv  agv       0 2026-12-07_23:34:17.956762455 fastrtps_port7006_el
  1914 -rw-r--r-- 1 agv  agv   52400 2026-12-07_21:31:23.121027832 fastrtps_port7007
 35497 -rw-rw-r-- 1 agv  agv       0 2026-12-07_23:34:18.116923382 fastrtps_port7007_el
  1977 -rw-r--r-- 1 agv  agv   52400 2026-12-07_21:31:23.476965994 fastrtps_port7008
 35506 -rw-rw-r-- 1 agv  agv       0 2026-12-07_23:34:18.120325186 fastrtps_port7008_el
 35572 -rw-r--r-- 1 agv  agv   52400 2026-12-07_23:34:18.423309089 fastrtps_port7009
 35573 -rw-rw-r-- 1 agv  agv       0 2026-12-07_23:34:18.423309089 fastrtps_port7009_el
  2105 -rw-r--r-- 1 agv  agv   52400 2026-12-07_21:31:23.830585657 fastrtps_port7010
 35624 -rw-rw-r-- 1 agv  agv       0 2026-12-07_23:34:18.471223745 fastrtps_port7010_el
  2140 -rw-r--r-- 1 agv  agv   52400 2026-12-07_21:31:23.904402137 fastrtps_port7011
 68604 -rw-rw-r-- 1 agv  agv       0 2026-12-08_00:06:12.585584992 fastrtps_port7011_el
  2216 -rw-r--r-- 1 agv  agv   52400 2026-12-07_21:31:24.068572198 fastrtps_port7012
 68690 -rw-rw-r-- 1 agv  agv       0 2026-12-08_00:06:12.637077079 fastrtps_port7012_el
  2286 -rw-r--r-- 1 agv  agv   52400 2026-12-07_21:31:24.123675818 fastrtps_port7013
 68802 -rw-rw-r-- 1 agv  agv       0 2026-12-08_00:06:12.703085410 fastrtps_port7013_el
  2339 -rw-r--r-- 1 agv  agv   52400 2026-12-07_21:31:24.141867331 fastrtps_port7014
 68943 -rw-rw-r-- 1 agv  agv       0 2026-12-08_00:06:12.819770941 fastrtps_port7014_el
 53330 -rw-r--r-- 1 agv  agv   52400 2026-12-07_23:46:18.766401565 fastrtps_port7015
 69628 -rw-rw-r-- 1 agv  agv       0 2026-12-08_00:06:13.339696967 fastrtps_port7015_el
 53426 -rw-r--r-- 1 agv  agv   52400 2026-12-07_23:46:18.825916492 fastrtps_port7016
 69634 -rw-rw-r-- 1 agv  agv       0 2026-12-08_00:06:13.340991264 fastrtps_port7016_el
 63509 -rw-r--r-- 1 agv  agv   52400 2026-12-08_00:06:07.821046541 fastrtps_port7017
 63511 -rw-rw-r-- 1 agv  agv       0 2026-12-08_00:06:07.821046541 fastrtps_port7017_el
 46331 -rw-r--r-- 1 agv  agv   52400 2026-12-07_23:36:03.508923097 fastrtps_port7018
 69647 -rw-rw-r-- 1 agv  agv       0 2026-12-08_00:06:13.344853966 fastrtps_port7018_el
 53577 -rw-r--r-- 1 agv  agv   52400 2026-12-07_23:46:18.878516863 fastrtps_port7019
 69662 -rw-rw-r-- 1 agv  agv       0 2026-12-08_00:06:13.349100185 fastrtps_port7019_el
 69706 -rw-r--r-- 1 agv  agv   52400 2026-12-08_00:06:13.359946534 fastrtps_port7020
 69708 -rw-rw-r-- 1 agv  agv       0 2026-12-08_00:06:13.359946534 fastrtps_port7020_el
 36913 -rw-r--r-- 1 agv  agv   52400 2026-12-07_23:34:19.839131506 fastrtps_port7021
 69839 -rw-rw-r-- 1 agv  agv       0 2026-12-08_00:06:13.399051007 fastrtps_port7021_el
 30388 -rw-r--r-- 1 agv  agv   52400 2026-12-07_22:55:06.549182832 fastrtps_port7022
 69899 -rw-rw-r-- 1 agv  agv       0 2026-12-08_00:06:13.430499690 fastrtps_port7022_el
 69962 -rw-r--r-- 1 agv  agv   52400 2026-12-08_00:06:13.457379467 fastrtps_port7023
 69978 -rw-rw-r-- 1 agv  agv       0 2026-12-08_00:06:13.457379467 fastrtps_port7023_el
 70024 -rw-r--r-- 1 agv  agv   52400 2026-12-08_00:06:13.478050282 fastrtps_port7024
 70031 -rw-rw-r-- 1 agv  agv       0 2026-12-08_00:06:13.478985620 fastrtps_port7024_el
 37122 -rw-r--r-- 1 agv  agv   52400 2026-12-07_23:34:19.889186307 fastrtps_port7025
 37124 -rw-rw-r-- 1 agv  agv       0 2026-12-07_23:34:19.889186307 fastrtps_port7025_el
 55213 -rw-r--r-- 1 agv  agv   52400 2026-12-07_23:46:19.965188022 fastrtps_port7026
 70070 -rw-rw-r-- 1 agv  agv       0 2026-12-08_00:06:13.504720647 fastrtps_port7026_el
 70090 -rw-r--r-- 1 agv  agv   52400 2026-12-08_00:06:13.516862499 fastrtps_port7027
 70091 -rw-rw-r-- 1 agv  agv       0 2026-12-08_00:06:13.516862499 fastrtps_port7027_el
  5459 -rw-r--r-- 1 agv  agv   52400 2026-12-07_21:31:27.619306569 fastrtps_port7028
 39038 -rw-rw-r-- 1 agv  agv       0 2026-12-07_23:34:22.571796870 fastrtps_port7028_el
  5927 -rw-r--r-- 1 agv  agv   52400 2026-12-07_21:31:28.523106165 fastrtps_port7029
 39230 -rw-rw-r-- 1 agv  agv       0 2026-12-07_23:34:22.898171024 fastrtps_port7029_el
  6059 -rw-r--r-- 1 agv  agv   52400 2026-12-07_21:31:28.837617914 fastrtps_port7030
 39348 -rw-rw-r-- 1 agv  agv       0 2026-12-07_23:34:22.977860478 fastrtps_port7030_el
  6268 -rw-r--r-- 1 agv  agv   52400 2026-12-07_21:31:29.522077169 fastrtps_port7031
 40029 -rw-rw-r-- 1 agv  agv       0 2026-12-07_23:34:25.686185423 fastrtps_port7031_el
  6889 -rw-r--r-- 1 agv  agv   52400 2026-12-07_21:31:40.416772446 fastrtps_port7032
 41060 -rw-rw-r-- 1 agv  agv       0 2026-12-07_23:34:40.449382617 fastrtps_port7032_el
 16112 -rw-r--r-- 1 agv  agv   52400 2026-12-07_22:43:19.884982340 fastrtps_port7033
 40282 -rw-rw-r-- 1 agv  agv       0 2026-12-07_23:34:26.630880871 fastrtps_port7033_el
 16228 -rw-r--r-- 1 agv  agv   52400 2026-12-07_22:43:20.002163995 fastrtps_port7034
 16294 -rw-r--r-- 1 agv  agv   52400 2026-12-07_22:43:20.037007548 fastrtps_port7035
   982 -rw-r--r-- 1 agv  agv      32 2026-12-07_21:09:25.240397907 sem.fastrtps_port17911_mutex
 35340 -rw-r--r-- 1 agv  agv      32 2026-12-07_23:34:15.557842261 sem.fastrtps_port17913_mutex
 73911 -rw-r--r-- 1 agv  agv      32 2026-12-08_00:06:20.297022425 sem.fastrtps_port17915_mutex
  1765 -rw-r--r-- 1 agv  agv      32 2026-12-07_21:31:20.952515040 sem.fastrtps_port17917_mutex
260059 -rw-r--r-- 1 agv  agv      32 2026-12-08_00:18:25.031803202 sem.fastrtps_port17919_mutex
  1837 -rw-r--r-- 1 agv  agv      32 2026-12-07_21:31:22.965572576 sem.fastrtps_port17921_mutex
  1884 -rw-r--r-- 1 agv  agv      32 2026-12-07_21:31:23.095576290 sem.fastrtps_port17923_mutex
  1925 -rw-r--r-- 1 agv  agv      32 2026-12-07_21:31:23.287581775 sem.fastrtps_port17925_mutex
  1948 -rw-r--r-- 1 agv  agv      32 2026-12-07_21:31:23.461586746 sem.fastrtps_port17927_mutex
  2077 -rw-r--r-- 1 agv  agv      32 2026-12-07_21:31:23.799596402 sem.fastrtps_port17929_mutex
 52886 -rw-r--r-- 1 agv  agv      32 2026-12-07_23:46:18.183384662 sem.fastrtps_port17931_mutex
  2164 -rw-r--r-- 1 agv  agv      32 2026-12-07_21:31:24.022992031 sem.fastrtps_port17933_mutex
  2172 -rw-r--r-- 1 agv  agv      32 2026-12-07_21:31:24.049603543 sem.fastrtps_port17935_mutex
  2185 -rw-r--r-- 1 agv  agv      32 2026-12-07_21:31:24.052316614 sem.fastrtps_port17937_mutex
  2222 -rw-r--r-- 1 agv  agv      32 2026-12-07_21:31:24.072604200 sem.fastrtps_port17939_mutex
  2272 -rw-r--r-- 1 agv  agv      32 2026-12-07_21:31:24.120065068 sem.fastrtps_port17941_mutex
  2444 -rw-r--r-- 1 agv  agv      32 2026-12-07_21:31:24.194826494 sem.fastrtps_port17943_mutex
 45753 -rw-r--r-- 1 agv  agv      32 2026-12-07_23:36:03.134151688 sem.fastrtps_port17945_mutex
 45781 -rw-r--r-- 1 agv  agv      32 2026-12-07_23:36:03.160290019 sem.fastrtps_port17947_mutex
 28970 -rw-r--r-- 1 agv  agv      32 2026-12-07_22:55:05.993974735 sem.fastrtps_port17949_mutex
 69324 -rw-r--r-- 1 agv  agv      32 2026-12-08_00:06:13.070779392 sem.fastrtps_port17951_mutex
 29115 -rw-r--r-- 1 agv  agv      32 2026-12-07_22:55:06.070269302 sem.fastrtps_port17953_mutex
 29175 -rw-r--r-- 1 agv  agv      32 2026-12-07_22:55:06.095181243 sem.fastrtps_port17955_mutex
 29227 -rw-r--r-- 1 agv  agv      32 2026-12-07_22:55:06.131978568 sem.fastrtps_port17957_mutex
 29453 -rw-r--r-- 1 agv  agv      32 2026-12-07_22:55:06.229981291 sem.fastrtps_port17959_mutex
  4820 -rw-r--r-- 1 agv  agv      32 2026-12-07_21:31:26.443671895 sem.fastrtps_port17961_mutex
  4910 -rw-r--r-- 1 agv  agv      32 2026-12-07_21:31:26.527674292 sem.fastrtps_port17963_mutex
  5373 -rw-r--r-- 1 agv  agv      32 2026-12-07_21:31:27.479701458 sem.fastrtps_port17965_mutex
  5676 -rw-r--r-- 1 agv  agv      32 2026-12-07_21:31:28.155720743 sem.fastrtps_port17967_mutex
  5978 -rw-r--r-- 1 agv  agv      32 2026-12-07_21:31:28.649734833 sem.fastrtps_port17969_mutex
  6180 -rw-r--r-- 1 agv  agv      32 2026-12-07_21:31:29.422756876 sem.fastrtps_port17971_mutex
  6817 -rw-r--r-- 1 agv  agv      32 2026-12-07_21:31:40.383068833 sem.fastrtps_port17973_mutex
 34407 -rw-r--r-- 1 agv  agv      32 2026-12-07_23:13:55.667122109 sem.fastrtps_port30411_mutex
 16038 -rw-r--r-- 1 agv  agv      32 2026-12-07_22:43:19.819197708 sem.fastrtps_port31411_mutex
   259 -rw-r--r-- 1 agv  agv      32 2026-12-07_21:08:46.264923705 sem.fastrtps_port31413_mutex
 16121 -rw-r--r-- 1 agv  agv      32 2026-12-07_22:43:19.921818717 sem.fastrtps_port31415_mutex
 16129 -rw-r--r-- 1 agv  agv      32 2026-12-07_22:43:19.936201027 sem.fastrtps_port31417_mutex
   987 -rw-r--r-- 1 agv  agv      32 2026-12-07_21:09:25.244713419 sem.fastrtps_port7000_mutex
  7139 -rw-r--r-- 1 agv  agv      32 2026-12-07_21:31:43.596508328 sem.fastrtps_port7001_mutex
   268 -rw-r--r-- 1 agv  agv      32 2026-12-07_21:08:46.270782209 sem.fastrtps_port7002_mutex
  1753 -rw-r--r-- 1 agv  agv      32 2026-12-07_21:31:20.916040439 sem.fastrtps_port7003_mutex
  1778 -rw-r--r-- 1 agv  agv      32 2026-12-07_21:31:20.962804308 sem.fastrtps_port7004_mutex
 73931 -rw-r--r-- 1 agv  agv      32 2026-12-08_00:06:20.320828092 sem.fastrtps_port7005_mutex
  1856 -rw-r--r-- 1 agv  agv      32 2026-12-07_21:31:23.006099404 sem.fastrtps_port7006_mutex
  1911 -rw-r--r-- 1 agv  agv      32 2026-12-07_21:31:23.120681759 sem.fastrtps_port7007_mutex
  1974 -rw-r--r-- 1 agv  agv      32 2026-12-07_21:31:23.476602020 sem.fastrtps_port7008_mutex
  1993 -rw-r--r-- 1 agv  agv      32 2026-12-07_21:31:23.479405989 sem.fastrtps_port7009_mutex
  2102 -rw-r--r-- 1 agv  agv      32 2026-12-07_21:31:23.830172845 sem.fastrtps_port7010_mutex
  2137 -rw-r--r-- 1 agv  agv      32 2026-12-07_21:31:23.903842721 sem.fastrtps_port7011_mutex
  2213 -rw-r--r-- 1 agv  agv      32 2026-12-07_21:31:24.066604028 sem.fastrtps_port7012_mutex
  2283 -rw-r--r-- 1 agv  agv      32 2026-12-07_21:31:24.123269152 sem.fastrtps_port7013_mutex
  2336 -rw-r--r-- 1 agv  agv      32 2026-12-07_21:31:24.138750013 sem.fastrtps_port7014_mutex
 53327 -rw-r--r-- 1 agv  agv      32 2026-12-07_23:46:18.762309658 sem.fastrtps_port7015_mutex
 53413 -rw-r--r-- 1 agv  agv      32 2026-12-07_23:46:18.821492209 sem.fastrtps_port7016_mutex
  2664 -rw-r--r-- 1 agv  agv      32 2026-12-07_21:31:24.321853555 sem.fastrtps_port7017_mutex
 46328 -rw-r--r-- 1 agv  agv      32 2026-12-07_23:36:03.508163137 sem.fastrtps_port7018_mutex
 53567 -rw-r--r-- 1 agv  agv      32 2026-12-07_23:46:18.873959585 sem.fastrtps_port7019_mutex
 30169 -rw-r--r-- 1 agv  agv      32 2026-12-07_22:55:06.469779004 sem.fastrtps_port7020_mutex
 30305 -rw-r--r-- 1 agv  agv      32 2026-12-07_22:55:06.512775422 sem.fastrtps_port7021_mutex
 30384 -rw-r--r-- 1 agv  agv      32 2026-12-07_22:55:06.548586189 sem.fastrtps_port7022_mutex
 69958 -rw-r--r-- 1 agv  agv      32 2026-12-08_00:06:13.452331760 sem.fastrtps_port7023_mutex
 70019 -rw-r--r-- 1 agv  agv      32 2026-12-08_00:06:13.474074797 sem.fastrtps_port7024_mutex
 30618 -rw-r--r-- 1 agv  agv      32 2026-12-07_22:55:06.618785399 sem.fastrtps_port7025_mutex
 55195 -rw-r--r-- 1 agv  agv      32 2026-12-07_23:46:19.947974140 sem.fastrtps_port7026_mutex
 47038 -rw-r--r-- 1 agv  agv      32 2026-12-07_23:36:03.870326848 sem.fastrtps_port7027_mutex
  5456 -rw-r--r-- 1 agv  agv      32 2026-12-07_21:31:27.618917222 sem.fastrtps_port7028_mutex
  5924 -rw-r--r-- 1 agv  agv      32 2026-12-07_21:31:28.522757160 sem.fastrtps_port7029_mutex
  6056 -rw-r--r-- 1 agv  agv      32 2026-12-07_21:31:28.837233962 sem.fastrtps_port7030_mutex
  6262 -rw-r--r-- 1 agv  agv      32 2026-12-07_21:31:29.521036777 sem.fastrtps_port7031_mutex
  6886 -rw-r--r-- 1 agv  agv      32 2026-12-07_21:31:40.416428036 sem.fastrtps_port7032_mutex
 16109 -rw-r--r-- 1 agv  agv      32 2026-12-07_22:43:19.884606889 sem.fastrtps_port7033_mutex
 16225 -rw-r--r-- 1 agv  agv      32 2026-12-07_22:43:20.001732509 sem.fastrtps_port7034_mutex
 16291 -rw-r--r-- 1 agv  agv      32 2026-12-07_22:43:20.036203863 sem.fastrtps_port7035_mutex
```

### Sürücü süreci

```text
    PID    PPID    PGID STAT                  STARTED     ELAPSED %CPU   RSS
  66071   66015   66015 Sl   Mon Dec  7 23:34:16 2026       44:07  3.7 43052
/home/agv/agv_ws/install/roboteq_driver/lib/roboteq_driver/roboteq_node --ros-args -r __node:=roboteq_driver --params-file /home/agv/agv_ws/install/bringup/share/bringup/config/roboteq.yaml --params-file /tmp/launch_params_hgp71wbx 
```

### Sürücü iş parçacıkları (tid, ad, durum, wchan)

```text
66071 roboteq_node S futex_do_wait
66078 roboteq_nod-ust S unix_stream_read_generic
66079 roboteq_nod-ust S futex_do_wait
66080 roboteq_node S futex_do_wait
66081 roboteq_node S futex_do_wait
66082 dds.shm.wdog S futex_do_wait
66083 dds.ev.0 S futex_do_wait
66084 dds.udp.17918 S futex_do_wait
66085 dds.udp.17900 S futex_do_wait
66086 dds.shm.17919 S futex_do_wait
66087 dds.udp.17919 S __skb_wait_for_more_packets
66088 dds.asyn.0.0 S futex_do_wait
66091 dds.shm.7006 S futex_do_wait
66092 dds.udp.7006 S __skb_wait_for_more_packets
66093 roboteq_node S futex_do_wait
66094 roboteq_node S poll_schedule_timeout.constprop.0
```

### Sürücünün eşlediği paylaşımlı bellek

```text
748da5789000-748da5810000 rw-s 00000000 00:1c 59096                      /dev/shm/fastrtps_68b2064fda5ba7b3 (deleted)
748da5897000-748da591e000 rw-s 00000000 00:1c 40988                      /dev/shm/fastrtps_10d988052cbb7ce2
748da591e000-748da59a5000 rw-s 00000000 00:1c 39957                      /dev/shm/fastrtps_e4577d718de3d9a5
748da59a5000-748da59b2000 rw-s 00000000 00:1c 5981                       /dev/shm/fastrtps_port17969
748da59b2000-748da5a39000 rw-s 00000000 00:1c 40204                      /dev/shm/fastrtps_21c790368017786c
748da5a39000-748da5a46000 rw-s 00000000 00:1c 16112                      /dev/shm/fastrtps_port7033
748da5a46000-748da5a53000 rw-s 00000000 00:1c 6183                       /dev/shm/fastrtps_port17971
748da5a53000-748da5a60000 rw-s 00000000 00:1c 6268                       /dev/shm/fastrtps_port7031
748da5a60000-748da5a6d000 rw-s 00000000 00:1c 5927                       /dev/shm/fastrtps_port7029
748da5a6d000-748da5a7a000 rw-s 00000000 00:1c 5682                       /dev/shm/fastrtps_port17967
748da5a7a000-748da5a87000 rw-s 00000000 00:1c 6059                       /dev/shm/fastrtps_port7030
748da5a87000-748da5b0e000 rw-s 00000000 00:1c 39129                      /dev/shm/fastrtps_e2007d730bf118be
748da5b0e000-748da5b95000 rw-s 00000000 00:1c 39274                      /dev/shm/fastrtps_c40aeafee70e2ccc
748da5b95000-748da5c1c000 rw-s 00000000 00:1c 38950                      /dev/shm/fastrtps_a9e0a56681ca2960
748da5c1c000-748da5c29000 rw-s 00000000 00:1c 5376                       /dev/shm/fastrtps_port17965
748da5c29000-748da5c36000 rw-s 00000000 00:1c 4913                       /dev/shm/fastrtps_port17963
748da5c36000-748da5c43000 rw-s 00000000 00:1c 5459                       /dev/shm/fastrtps_port7028
748da5c50000-748da5c5d000 rw-s 00000000 00:1c 37122                      /dev/shm/fastrtps_port7025
748da5c5d000-748da5c6a000 rw-s 00000000 00:1c 29230                      /dev/shm/fastrtps_port17957
748da5e33000-748da5eba000 rw-s 00000000 00:1c 36455                      /dev/shm/fastrtps_6c2be7544337649f
748da5f75000-748da5ffc000 rw-s 00000000 00:1c 40700                      /dev/shm/fastrtps_6912f32b1294b424
748dac034000-748dac041000 rw-s 00000000 00:1c 1756                       /dev/shm/fastrtps_port7003
748dac26a000-748dac2f1000 rw-s 00000000 00:1c 35985                      /dev/shm/fastrtps_8d6ca5804ae2a5ad
748dac2f1000-748dac378000 rw-s 00000000 00:1c 35339                      /dev/shm/fastrtps_f4e399cb57d43890
748dac6d1000-748dac6de000 rw-s 00000000 00:1c 35343                      /dev/shm/fastrtps_port17913
748db4002000-748db400f000 rw-s 00000000 00:1c 1768                       /dev/shm/fastrtps_port17917
748db400f000-748db401c000 rw-s 00000000 00:1c 2225                       /dev/shm/fastrtps_port17939
748db4029000-748db40b0000 rw-s 00000000 00:1c 1764                       /dev/shm/fastrtps_d04500d51c480402
748db40e4000-748db416b000 rw-s 00000000 00:1c 35562                      /dev/shm/fastrtps_37ffcdd8604380f1
748db416b000-748db4178000 rw-s 00000000 00:1c 985                        /dev/shm/fastrtps_port17911
748db4178000-748db4185000 rw-s 00000000 00:1c 35585                      /dev/shm/fastrtps_port17927
748db4185000-748db4192000 rw-s 00000000 00:1c 2105                       /dev/shm/fastrtps_port7010
748db4192000-748db419f000 rw-s 00000000 00:1c 35572                      /dev/shm/fastrtps_port7009
748db419f000-748db41ac000 rw-s 00000000 00:1c 7142                       /dev/shm/fastrtps_port7001
748db41ac000-748db4233000 rw-s 00000000 00:1c 35458                      /dev/shm/fastrtps_fba92c66c3a78cdd
748db4233000-748db4240000 rw-s 00000000 00:1c 1928                       /dev/shm/fastrtps_port17925
748db4286000-748db4293000 rw-s 00000000 00:1c 41342                      /dev/shm/fastrtps_port7004
748db42ad000-748db42ba000 rw-s 00000000 00:1c 6820                       /dev/shm/fastrtps_port17973
748db42ba000-748db42c7000 rw-s 00000000 00:1c 6889                       /dev/shm/fastrtps_port7032
748db42c7000-748db42d4000 rw-s 00000000 00:1c 35467                      /dev/shm/fastrtps_port17923
748db42d4000-748db42e1000 rw-s 00000000 00:1c 1914                       /dev/shm/fastrtps_port7007
748db42e1000-748db4368000 rw-s 00000000 00:1c 35545                      /dev/shm/fastrtps_e0ab1030957e3db9
748db4368000-748db43ef000 rw-s 00000000 00:1c 35465                      /dev/shm/fastrtps_f8e1f41b48d92831
748db43ef000-748db43fc000 rw-s 00000000 00:1c 1840                       /dev/shm/fastrtps_port17921
748db4416000-748db4423000 rw-s 00000000 00:1c 1977                       /dev/shm/fastrtps_port7008
748db469d000-748db46aa000 rw-s 00000000 00:1c 2175                       /dev/shm/fastrtps_port17935
748db46aa000-748db46b7000 rw-s 00000000 00:1c 52986                      /dev/shm/fastrtps_port17937
748db4777000-748db47fe000 rw-s 00000000 00:1c 35433                      /dev/shm/fastrtps_736726b9cfc3938e
748db676b000-748db6778000 rw-s 00000000 00:1c 35450                      /dev/shm/fastrtps_port7006 (deleted)
748db67a2000-748db67af000 rw-s 00000000 00:1c 35435                      /dev/shm/fastrtps_port17919 (deleted)
748db690a000-748db690f000 rw-s 00000000 00:1c 227                        /dev/shm/shm-event-notifier-error-accounting-876 (deleted)
748db690f000-748db6914000 rw-s 00000000 00:1c 226                        /dev/shm/shm-event-notifier-error-accounting-876 (deleted)
748db6914000-748db6919000 rw-s 00000000 00:1c 225                        /dev/shm/shm-event-notifier-error-accounting-876 (deleted)
748db6919000-748db691e000 rw-s 00000000 00:1c 224                        /dev/shm/shm-event-notifier-error-accounting-876 (deleted)
748db7e13000-748db7e14000 r--s 00000000 00:1c 9                          /dev/shm/lttng-ust-wait-8-1000
748db827e000-748db827f000 r--s 00000000 00:1c 2                          /dev/shm/lttng-ust-wait-8
```

### Sürücünün açık dosyaları

```text
   
0 -> pipe:[152995] 
1 -> pipe:[152996] 
10 -> /home/agv/.ros/log/roboteq_node_66071_1796675657920.log 
11 -> socket:[151102] 
12 -> socket:[151103] 
13 -> /dev/shm/fastrtps_736726b9cfc3938e_el 
14 -> anon_inode:[eventfd] 
15 -> anon_inode:[eventpoll] 
16 -> anon_inode:[timerfd] 
17 -> socket:[151111] 
18 -> socket:[151112] 
19 -> /dev/shm/fastrtps_port17919_el 
2 -> pipe:[152997] 
20 -> socket:[151113] 
21 -> socket:[151114] 
22 -> socket:[151115] 
23 -> /dev/shm/fastrtps_port7006_el 
24 -> socket:[151122] 
25 -> /dev/ttyS3 
3 -> socket:[152998] 
4 -> socket:[153001] 
5 -> pipe:[153000] 
6 -> /dev/shm/shm-event-notifier-error-accounting-876 (deleted)
7 -> /dev/shm/shm-event-notifier-error-accounting-876 (deleted)
8 -> /dev/shm/shm-event-notifier-error-accounting-876 (deleted)
9 -> /dev/shm/shm-event-notifier-error-accounting-876 (deleted)
```

### UDP soketleri (Recv-Q dahil)

```text
UNCONN 0      0            0.0.0.0:17900      0.0.0.0:*    users:(("slip_gate",pid=66244,fd=18))      
UNCONN 0      0            0.0.0.0:17900      0.0.0.0:*    users:(("twist_mux",pid=66073,fd=18))      
UNCONN 212480 0            0.0.0.0:17900      0.0.0.0:*    users:(("roboteq_node",pid=66071,fd=18))   
UNCONN 0      0            0.0.0.0:17900      0.0.0.0:*    users:(("agv_manager",pid=65973,fd=18))    
UNCONN 0      0            0.0.0.0:17912      0.0.0.0:*    users:(("agv_manager",pid=65973,fd=17))    
UNCONN 0      0            0.0.0.0:17913      0.0.0.0:*    users:(("agv_manager",pid=65973,fd=20))    
UNCONN 212160 0            0.0.0.0:17918      0.0.0.0:*    users:(("roboteq_node",pid=66071,fd=17))   
UNCONN 0      0            0.0.0.0:17919      0.0.0.0:*    users:(("roboteq_node",pid=66071,fd=20))   
UNCONN 0      0            0.0.0.0:17920      0.0.0.0:*    users:(("twist_mux",pid=66073,fd=17))      
UNCONN 0      0            0.0.0.0:17921      0.0.0.0:*    users:(("twist_mux",pid=66073,fd=20))      
UNCONN 0      0            0.0.0.0:17968      0.0.0.0:*    users:(("slip_gate",pid=66244,fd=17))      
UNCONN 0      0            0.0.0.0:17969      0.0.0.0:*    users:(("slip_gate",pid=66244,fd=20))      
UNCONN 0      0       192.168.1.14:59489      0.0.0.0:*    users:(("roboteq_node",pid=66071,fd=22))   
UNCONN 0      0            0.0.0.0:7003       0.0.0.0:*    users:(("agv_manager",pid=65973,fd=24))    
UNCONN 0      0            0.0.0.0:7006       0.0.0.0:*    users:(("roboteq_node",pid=66071,fd=24))   
UNCONN 0      0            0.0.0.0:7008       0.0.0.0:*    users:(("twist_mux",pid=66073,fd=24))      
UNCONN 0      0            0.0.0.0:7031       0.0.0.0:*    users:(("slip_gate",pid=66244,fd=24))      
UNCONN 0      0            0.0.0.0:56291      0.0.0.0:*    users:(("agv_manager",pid=65973,fd=21))    
UNCONN 0      0       192.168.1.14:44028      0.0.0.0:*    users:(("twist_mux",pid=66073,fd=22))      
UNCONN 0      0       192.168.1.14:35849      0.0.0.0:*    users:(("slip_gate",pid=66244,fd=22))      
UNCONN 0      0            0.0.0.0:40012      0.0.0.0:*    users:(("twist_mux",pid=66073,fd=21))      
UNCONN 0      0            0.0.0.0:56441      0.0.0.0:*    users:(("slip_gate",pid=66244,fd=21))      
UNCONN 0      0            0.0.0.0:52351      0.0.0.0:*    users:(("roboteq_node",pid=66071,fd=21))   
UNCONN 0      0       192.168.1.14:48862      0.0.0.0:*    users:(("agv_manager",pid=65973,fd=22))
```

### ROS süreçleri

```text
    866       1     866 Mon Dec  7 20:04:31 2026    04:13:53 Ss    0.0  4464 avahi-daemon: running [agv-bolt.local]
   1274    1221    1274 Mon Dec  7 20:04:33 2026    04:13:50 Ss    0.0  4228 bash /home/agv/agv_ws/src/web/mobile_server/tools/usb/agv_usb_link.sh
   2492       1    2492 Mon Dec  7 20:06:59 2026    04:11:24 Ssl   0.1 14968 /home/agv/.vscode-server/code-2c33b50b16c472efe58357d1d2a8a5414bc23fbf --cli-data-dir /home/agv/.vscode-server/cli agent host
   2618       1    2409 Mon Dec  7 20:07:32 2026    04:10:51 S     0.0  1856 sh /home/agv/.vscode-server/cli/servers/Stable-2c33b50b16c472efe58357d1d2a8a5414bc23fbf/server/bin/code-server --connection-token=remotessh --accept-server-license-terms --agent-host-
   2622    2618    2409 Mon Dec  7 20:07:32 2026    04:10:51 Sl    0.3 194784 /home/agv/.vscode-server/cli/servers/Stable-2c33b50b16c472efe58357d1d2a8a5414bc23fbf/server/node /home/agv/.vscode-server/cli/servers/Stable-2c33b50b16c472efe58357d1d2a8a5414bc23fbf/
   2711    2622    2409 Mon Dec  7 20:07:34 2026    04:10:49 Sl    0.1 66776 /home/agv/.vscode-server/cli/servers/Stable-2c33b50b16c472efe58357d1d2a8a5414bc23fbf/server/node /home/agv/.vscode-server/cli/servers/Stable-2c33b50b16c472efe58357d1d2a8a5414bc23fbf/s
   2875    2711    2875 Mon Dec  7 20:07:44 2026    04:10:40 Ss+   0.0  3848 /usr/bin/bash --init-file /home/agv/.vscode-server/cli/servers/Stable-2c33b50b16c472efe58357d1d2a8a5414bc23fbf/server/out/vs/workbench/contrib/terminal/common/scripts/shellIntegration
  11899       1   11688 Mon Dec  7 20:38:37 2026    03:39:47 S     0.0  1964 sh /home/agv/.vscode-server/cli/servers/Stable-fd90a6deb021003d28f232fd2199a70348aa3d28/server/bin/code-server --connection-token=remotessh --accept-server-license-terms --start-serve
  11903   11899   11688 Mon Dec  7 20:38:37 2026    03:39:47 Sl    0.2 195544 /home/agv/.vscode-server/cli/servers/Stable-fd90a6deb021003d28f232fd2199a70348aa3d28/server/node /home/agv/.vscode-server/cli/servers/Stable-fd90a6deb021003d28f232fd2199a70348aa3d28/
  11933   11903   11688 Mon Dec  7 20:38:37 2026    03:39:46 Sl    0.1 79792 /home/agv/.vscode-server/cli/servers/Stable-fd90a6deb021003d28f232fd2199a70348aa3d28/server/node /home/agv/.vscode-server/cli/servers/Stable-fd90a6deb021003d28f232fd2199a70348aa3d28/s
  11947   11903   11688 Mon Dec  7 20:38:37 2026    03:39:46 Sl    0.1 75892 /home/agv/.vscode-server/cli/servers/Stable-fd90a6deb021003d28f232fd2199a70348aa3d28/server/node /home/agv/.vscode-server/cli/servers/Stable-fd90a6deb021003d28f232fd2199a70348aa3d28/s
  12012   11903   11688 Mon Dec  7 20:38:38 2026    03:39:45 Sl    0.5 234356 /home/agv/.vscode-server/cli/servers/Stable-fd90a6deb021003d28f232fd2199a70348aa3d28/server/node --dns-result-order=ipv4first /home/agv/.vscode-server/cli/servers/Stable-fd90a6deb021
  12921   11933   12921 Mon Dec  7 20:39:23 2026    03:39:01 Ss+   0.0  6092 /bin/bash --init-file /home/agv/.vscode-server/cli/servers/Stable-fd90a6deb021003d28f232fd2199a70348aa3d28/server/out/vs/workbench/contrib/terminal/common/scripts/shellIntegration-bas
  13282   12012   11688 Mon Dec  7 20:39:50 2026    03:38:33 Sl    0.0 69000 /home/agv/.vscode-server/cli/servers/Stable-fd90a6deb021003d28f232fd2199a70348aa3d28/server/node /home/agv/.vscode-server/cli/servers/Stable-fd90a6deb021003d28f232fd2199a70348aa3d28/s
  27052       1   27047 Mon Dec  7 21:08:44 2026    03:09:39 Sl    0.1 72760 /usr/bin/python3 -c from ros2cli.daemon.daemonize import main; main() --name ros2-daemon --ros-domain-id 96 --rmw-implementation rmw_fastrtps_cpp
  31516    1228   31516 Mon Dec  7 21:29:52 2026    02:48:31 Ss    0.0 10612 sshd: agv [priv]
  31582   31516   31516 Mon Dec  7 21:29:53 2026    02:48:31 S     0.0  7180 sshd: agv@pts/2
  31618    1228   31618 Mon Dec  7 21:29:58 2026    02:48:26 Ss    0.0 10636 sshd: agv [priv]
  31661   31618   31618 Mon Dec  7 21:29:58 2026    02:48:26 S     0.0  7196 sshd: agv@pts/4
  31958       1   31958 Mon Dec  7 21:31:17 2026    02:47:06 Ss    0.0  8524 tmux new-session -d -s autonomy bash -c export ROS_DOMAIN_ID=42; source /opt/ros/jazzy/setup.bash; source /home/agv/agv_ws/install/setup.bash; ros2 launch bringup autonomy.launch.py
  31993       1   31989 Mon Dec  7 21:31:19 2026    02:47:04 Sl    0.3 82772 /usr/bin/python3 -c from ros2cli.daemon.daemonize import main; main() --name ros2-daemon --ros-domain-id 42 --rmw-implementation rmw_fastrtps_cpp
  32928    1228   32928 Mon Dec  7 21:33:00 2026    02:45:23 Ss    0.0 10612 sshd: agv [priv]
  32979   32928   32928 Mon Dec  7 21:33:01 2026    02:45:23 S     0.0  7168 sshd: agv@pts/9
  51813   12012   11688 Mon Dec  7 22:51:42 2026    01:26:42 Sl    0.3 240552 /home/agv/.vscode-server/extensions/anthropic.claude-code-2.1.337-linux-x64/resources/native-binary/claude --output-format stream-json --verbose --input-format stream-json --max-thin
  55203   11933   55203 Mon Dec  7 23:03:38 2026    01:14:46 Ss+   0.0  6096 /bin/bash --init-file /home/agv/.vscode-server/cli/servers/Stable-fd90a6deb021003d28f232fd2199a70348aa3d28/server/out/vs/workbench/contrib/terminal/common/scripts/shellIntegration-bas
  58010   12012   11688 Mon Dec  7 23:13:34 2026    01:04:50 Sl    0.5 254520 /home/agv/.vscode-server/extensions/anthropic.claude-code-2.1.337-linux-x64/resources/native-binary/claude --output-format stream-json --verbose --input-format stream-json --max-thin
  58244       1   58233 Mon Dec  7 23:13:54 2026    01:04:29 Sl    0.0 36364 /opt/ros/jazzy/lib/laser_filters/scan_to_scan_filter_chain --ros-args -r __node:=scan_body_filter -r scan:=scan_raw -r scan_filtered:=scan --params-file /tmp/claude-1000/s/36127038719
  65944   31958   65944 Mon Dec  7 23:34:12 2026       44:12 Ssl+  0.1 41588 /usr/bin/python3 /opt/ros/jazzy/bin/ros2 launch bringup autonomy.launch.py
  65953   31958   31958 Mon Dec  7 23:34:12 2026       44:12 S     0.0  1900 sh -c cat >> /home/agv/agv_ws/test_logs/autonomy/autonomy_2026-12-07_233413.log
  65973   65944   65944 Mon Dec  7 23:34:13 2026       44:10 Rl+  71.1 139512 /usr/bin/python3 /home/agv/agv_ws/install/agv_manager/lib/agv_manager/agv_manager --ros-args -r __node:=agv_manager --params-file /home/agv/agv_ws/install/agv_manager/share/agv_manag
  66014   65973   66014 Mon Dec  7 23:34:14 2026       44:09 Ss    0.0 11784 /usr/bin/python3 -m agv_manager.nodes.process_guard
  66015   65973   66015 Mon Dec  7 23:34:15 2026       44:09 Ssl   0.0 41668 /usr/bin/python3 /opt/ros/jazzy/bin/ros2 launch bringup manual_drive.launch.py mux:=true odom_tf:=false normal_speed:=0.60 boost_factor:=1.6666667 gamepad:=true
  66016   65973   66016 Mon Dec  7 23:34:15 2026       44:09 Ssl   0.0 41576 /usr/bin/python3 /opt/ros/jazzy/bin/ros2 launch hokuyo_bringup hokuyo.launch.py
  66017   65973   66017 Mon Dec  7 23:34:15 2026       44:09 Ssl   0.0 41708 /usr/bin/python3 /opt/ros/jazzy/bin/ros2 launch realsense_bringup realsense.launch.py config_file:=/home/agv/agv_ws/install/realsense_bringup/share/realsense_bringup/config/realsense_
  66018   65973   66018 Mon Dec  7 23:34:15 2026       44:09 Ssl   0.0 41800 /usr/bin/python3 /opt/ros/jazzy/bin/ros2 launch description description.launch.py rviz:=false
  66019   65973   66019 Mon Dec  7 23:34:15 2026       44:09 Ssl   0.0 41828 /usr/bin/python3 /opt/ros/jazzy/bin/ros2 launch localization localization.launch.py slam:=false lidar_vx:=true
  66068   66017   66017 Mon Dec  7 23:34:16 2026       44:07 Sl    5.7 99048 /opt/ros/jazzy/lib/realsense2_camera/realsense2_camera_node --ros-args --log-level info --ros-args -r __node:=camera -r __ns:=/camera --params-file /tmp/launch_params_877s3w6d --param
  66071   66015   66015 Mon Dec  7 23:34:16 2026       44:07 Sl    3.7 43052 /home/agv/agv_ws/install/roboteq_driver/lib/roboteq_driver/roboteq_node --ros-args -r __node:=roboteq_driver --params-file /home/agv/agv_ws/install/bringup/share/bringup/config/robote
  66072   66015   66015 Mon Dec  7 23:34:16 2026       44:07 Sl    4.2 83468 /usr/bin/python3 /home/agv/agv_ws/install/udp_teleop/lib/udp_teleop/udp_teleop_node --ros-args -r __node:=udp_teleop --params-file /home/agv/agv_ws/install/bringup/share/bringup/confi
  66073   66015   66015 Mon Dec  7 23:34:16 2026       44:07 Rl    1.5 42432 /opt/ros/jazzy/lib/twist_mux/twist_mux --ros-args -r __node:=twist_mux --params-file /home/agv/agv_ws/install/bringup/share/bringup/config/twist_mux.yaml -r cmd_vel_out:=/cmd_vel
  66074   66015   66015 Mon Dec  7 23:34:16 2026       44:07 Sl    2.0 82716 /usr/bin/python3 /home/agv/agv_ws/install/plc_driver/lib/plc_driver/plc_node --ros-args -r __node:=plc_driver --params-file /home/agv/agv_ws/install/bringup/share/bringup/config/plc.y
  66075   66015   66015 Mon Dec  7 23:34:16 2026       44:07 Rl    4.7 86104 /usr/bin/python3 /home/agv/agv_ws/install/gamepad_udp_sender/lib/gamepad_udp_sender/gamepad_udp_sender --ros-args -r __node:=gamepad_udp_sender --params-file /home/agv/agv_ws/install/
  66132   66016   66016 Mon Dec  7 23:34:17 2026       44:07 Sl    1.5 43172 /opt/ros/jazzy/lib/urg_node/urg_node_driver --ros-args -r __node:=urg_node --params-file /home/agv/agv_ws/install/hokuyo_bringup/share/hokuyo_bringup/config/hokuyo.yaml --params-file 
  66133   66016   66016 Mon Dec  7 23:34:17 2026       44:07 Sl    3.3 51428 /opt/ros/jazzy/lib/laser_filters/scan_to_scan_filter_chain --ros-args -r __node:=scan_body_filter --params-file /tmp/launch_params_fvig6bpi -r scan:=scan_raw -r scan_filtered:=scan
  66192   66018   66018 Mon Dec  7 23:34:18 2026       44:06 Sl    1.7 45804 /opt/ros/jazzy/lib/robot_state_publisher/robot_state_publisher --ros-args --params-file /tmp/launch_params_war0uex4
  66244   66019   66019 Mon Dec  7 23:34:18 2026       44:06 Sl   11.1 86984 /usr/bin/python3 /home/agv/agv_ws/install/odom_fusion/lib/odom_fusion/slip_gate --ros-args -r __node:=slip_gate --params-file /home/agv/agv_ws/install/localization/share/localization/
  66245   66019   66019 Mon Dec  7 23:34:18 2026       44:06 Rl   43.3 88616 /usr/bin/python3 /home/agv/agv_ws/install/odom_fusion/lib/odom_fusion/imu_preprocess --ros-args -r __node:=imu_preprocess --params-file /home/agv/agv_ws/install/localization/share/loc
  66246   66019   66019 Mon Dec  7 23:34:18 2026       44:06 Sl    9.9 53012 /opt/ros/jazzy/lib/robot_localization/ekf_node --ros-args -r __node:=ekf_filter_node --params-file /home/agv/agv_ws/install/localization/share/localization/config/ekf.yaml --params-fi
  66628   65944   65944 Mon Dec  7 23:34:32 2026       43:52 Sl+   3.8 136484 node /home/agv/agv_ws/install/mobile_server/share/mobile_server/src/index.js
  66686   31958   66686 Mon Dec  7 23:34:36 2026       43:48 Ssl+  0.0 41612 /usr/bin/python3 /opt/ros/jazzy/bin/ros2 launch agv_console agv_console.launch.py port:=8090
  66695   31958   31958 Mon Dec  7 23:34:36 2026       43:48 S     0.0  1904 sh -c cat >> /home/agv/agv_ws/test_logs/autonomy/console_2026-12-07_233437.log
  66722   66686   66686 Mon Dec  7 23:34:38 2026       43:46 Sl+  30.7 106304 /usr/bin/python3 /home/agv/agv_ws/install/agv_console/lib/agv_console/agv_console --ros-args -r __node:=agv_console --params-file /home/agv/agv_ws/install/agv_console/share/agv_conso
  79167   65973   79167 Tue Dec  8 00:06:10 2026       12:14 Ssl   0.1 43020 /usr/bin/python3 /opt/ros/jazzy/bin/ros2 launch navigation navigation.launch.py map_id:=zemin maps_root:=/home/agv/agv_ws/maps/nav navigation_autostart:=false
  79171   79167   79167 Tue Dec  8 00:06:11 2026       12:13 Sl    4.7 58308 /opt/ros/jazzy/lib/nav2_map_server/map_server --ros-args -r __node:=map_server --params-file /tmp/agv_nav2_params_v4b9uv60.yaml --params-file /tmp/launch_params_597kaz44 --params-file
  79172   79167   79167 Tue Dec  8 00:06:11 2026       12:13 Rl    8.4 66024 /opt/ros/jazzy/lib/nav2_amcl/amcl --ros-args -r __node:=amcl --params-file /tmp/agv_nav2_params_v4b9uv60.yaml --params-file /tmp/launch_params_565ka5ya
  79173   79167   79167 Tue Dec  8 00:06:11 2026       12:13 Sl    6.8 98984 /opt/ros/jazzy/lib/nav2_planner/planner_server --ros-args -r __node:=planner_server --params-file /tmp/agv_nav2_params_v4b9uv60.yaml --params-file /tmp/launch_params_40cr_n32
  79174   79167   79167 Tue Dec  8 00:06:11 2026       12:13 Sl    4.8 58368 /opt/ros/jazzy/lib/nav2_map_server/map_server --ros-args -r __node:=keepout_filter_mask_server --params-file /tmp/agv_nav2_params_v4b9uv60.yaml --params-file /tmp/launch_params_ppdaex
  79175   79167   79167 Tue Dec  8 00:06:11 2026       12:13 Sl    4.6 53672 /opt/ros/jazzy/lib/nav2_map_server/costmap_filter_info_server --ros-args -r __node:=keepout_costmap_filter_info_server --params-file /tmp/agv_nav2_params_v4b9uv60.yaml --params-file /
  79176   79167   79167 Tue Dec  8 00:06:11 2026       12:13 Sl    4.7 58488 /opt/ros/jazzy/lib/nav2_map_server/map_server --ros-args -r __node:=speed_filter_mask_server --params-file /tmp/agv_nav2_params_v4b9uv60.yaml --params-file /tmp/launch_params_1a8hfe9c
  79177   79167   79167 Tue Dec  8 00:06:11 2026       12:13 Sl    4.7 53744 /opt/ros/jazzy/lib/nav2_map_server/costmap_filter_info_server --ros-args -r __node:=speed_costmap_filter_info_server --params-file /tmp/agv_nav2_params_v4b9uv60.yaml --params-file /tm
  79178   79167   79167 Tue Dec  8 00:06:11 2026       12:13 Sl    4.6 53996 /opt/ros/jazzy/lib/nav2_map_server/costmap_filter_info_server --ros-args -r __node:=slow_cost_filter_info_server --params-file /tmp/agv_nav2_params_v4b9uv60.yaml --params-file /tmp/la
  79183   79167   79167 Tue Dec  8 00:06:11 2026       12:13 Sl    8.2 82576 /opt/ros/jazzy/lib/nav2_controller/controller_server --ros-args -r __node:=controller_server --params-file /tmp/agv_nav2_params_v4b9uv60.yaml --params-file /home/agv/agv_ws/install/na
  79184   79167   79167 Tue Dec  8 00:06:11 2026       12:13 Sl   18.4 52060 /home/agv/agv_ws/install/agv_collision_monitor/lib/agv_collision_monitor/agv_collision_monitor --ros-args -r __node:=agv_collision_monitor --params-file /home/agv/agv_ws/install/navig
  79187   79167   79167 Tue Dec  8 00:06:11 2026       12:13 Sl    8.7 52848 /home/agv/agv_ws/install/agv_recovery/lib/agv_recovery/agv_recovery --ros-args -r __node:=agv_recovery --params-file /home/agv/agv_ws/install/navigation/share/navigation/config/recove
  79189   79167   79167 Tue Dec  8 00:06:11 2026       12:13 Sl   10.0 48396 /home/agv/agv_ws/install/agv_motion_health/lib/agv_motion_health/agv_motion_health --ros-args -r __node:=agv_motion_health --params-file /home/agv/agv_ws/install/navigation/share/navi
  79190   79167   79167 Tue Dec  8 00:06:11 2026       12:13 Sl    5.7 47948 /opt/ros/jazzy/lib/nav2_lifecycle_manager/lifecycle_manager --ros-args -r __node:=lifecycle_manager_localization --params-file /tmp/agv_nav2_params_v4b9uv60.yaml --params-file /tmp/la
  79194   79167   79167 Tue Dec  8 00:06:11 2026       12:13 Rl    7.3 49152 /opt/ros/jazzy/lib/nav2_lifecycle_manager/lifecycle_manager --ros-args -r __node:=lifecycle_manager_navigation --params-file /tmp/agv_nav2_params_v4b9uv60.yaml --params-file /tmp/laun
  79195   79167   79167 Tue Dec  8 00:06:11 2026       12:13 Rl    8.7 49856 /opt/ros/jazzy/lib/nav2_lifecycle_manager/lifecycle_manager --ros-args -r __node:=lifecycle_manager_filters --params-file /tmp/agv_nav2_params_v4b9uv60.yaml --params-file /tmp/launch_
  79437   65973   79437 Tue Dec  8 00:06:15 2026       12:08 Ssl   0.1 41804 /usr/bin/python3 /opt/ros/jazzy/bin/ros2 launch navigation detour.launch.py
  79456   79437   79437 Tue Dec  8 00:06:19 2026       12:05 Sl    0.3 49368 /opt/ros/jazzy/lib/nav2_planner/planner_server --ros-args -r __node:=detour_planner -r __ns:=/detour --params-file /home/agv/agv_ws/install/navigation/share/navigation/config/detour.y
  80208    1228   80208 Tue Dec  8 00:08:29 2026       09:55 Ss    0.0 10708 sshd: agv [priv]
  80254   80208   80208 Tue Dec  8 00:08:29 2026       09:55 S     0.0  7532 sshd: agv@notty
  80306    1228   80306 Tue Dec  8 00:08:34 2026       09:49 Ss    0.0 10740 sshd: agv [priv]
  80362   80306   80306 Tue Dec  8 00:08:34 2026       09:49 S     0.0  7264 sshd: agv@pts/11
  80406   80263   80255 Tue Dec  8 00:08:35 2026       09:48 Sl    0.2 22768 /home/agv/.vscode-server/code-2c33b50b16c472efe58357d1d2a8a5414bc23fbf command-shell --cli-data-dir /home/agv/.vscode-server/cli --parent-process-id 80263 --on-host=127.0.0.1 --on-por
  80437    2622    2409 Tue Dec  8 00:08:36 2026       09:48 Sl    3.4 498628 /home/agv/.vscode-server/cli/servers/Stable-2c33b50b16c472efe58357d1d2a8a5414bc23fbf/server/node --dns-result-order=ipv4first /home/agv/.vscode-server/cli/servers/Stable-2c33b50b16c4
  80459    2492    2492 Tue Dec  8 00:08:36 2026       09:47 S     0.0  1964 sh /home/agv/.vscode-server/cli/servers/Stable-fd90a6deb021003d28f232fd2199a70348aa3d28/server/bin/code-server --socket-path /tmp/code-a6e9ddf7-e830-4763-8831-2110d30a7d45 --agent-hos
  80463   80459    2492 Tue Dec  8 00:08:36 2026       09:47 Sl    0.3 98024 /home/agv/.vscode-server/cli/servers/Stable-fd90a6deb021003d28f232fd2199a70348aa3d28/server/node /home/agv/.vscode-server/cli/servers/Stable-fd90a6deb021003d28f232fd2199a70348aa3d28/s
  80464    2622    2409 Tue Dec  8 00:08:37 2026       09:47 Sl    0.2 69156 /home/agv/.vscode-server/cli/servers/Stable-2c33b50b16c472efe58357d1d2a8a5414bc23fbf/server/node /home/agv/.vscode-server/cli/servers/Stable-2c33b50b16c472efe58357d1d2a8a5414bc23fbf/s
  80488    1228   80488 Tue Dec  8 00:08:37 2026       09:46 Ss    0.0 10716 sshd: agv [priv]
  80557   80488   80488 Tue Dec  8 00:08:38 2026       09:46 S     0.0  7264 sshd: agv@pts/15
  80647   80463    2492 Tue Dec  8 00:08:41 2026       09:42 Sl    0.6 161760 /home/agv/.vscode-server/cli/servers/Stable-fd90a6deb021003d28f232fd2199a70348aa3d28/server/node /home/agv/.vscode-server/cli/servers/Stable-fd90a6deb021003d28f232fd2199a70348aa3d28/
  80681   80647    2492 Tue Dec  8 00:08:44 2026       09:40 Sl    0.0 70704 /home/agv/.vscode-server/cli/servers/Stable-fd90a6deb021003d28f232fd2199a70348aa3d28/server/node_modules/@microsoft/copilot-sdk-linux-x64/prebuilds/linux-x64/copilot-runtime --headles
  80712   80437    2409 Tue Dec  8 00:08:45 2026       09:38 Sl    0.0 82480 /home/agv/.vscode-server/cli/servers/Stable-2c33b50b16c472efe58357d1d2a8a5414bc23fbf/server/node /home/agv/.vscode-server/cli/servers/Stable-2c33b50b16c472efe58357d1d2a8a5414bc23fbf/s
  80889    2711   80889 Tue Dec  8 00:08:51 2026       09:32 Ss+   0.0  5920 /usr/bin/bash --init-file /home/agv/.vscode-server/cli/servers/Stable-2c33b50b16c472efe58357d1d2a8a5414bc23fbf/server/out/vs/workbench/contrib/terminal/common/scripts/shellIntegration
  81915   80437    2409 Tue Dec  8 00:11:20 2026       07:03 Sl    3.3 290152 /home/agv/.vscode-server/extensions/anthropic.claude-code-2.1.337-linux-x64/resources/native-binary/claude --output-format stream-json --verbose --input-format stream-json --max-thin
```

### Ortam (sürücü)

```text
AMENT_PREFIX_PATH=/home/agv/agv_ws/install/bringup:/home/agv/agv_ws/install/gamepad_udp_sender:/home/agv/agv_ws/install/udp_teleop:/home/agv/agv_ws/install/roboteq_driver:/home/agv/agv_ws/install/realsense_bringup:/home/agv/agv_ws/install/plc_driver:/home/agv/agv_ws/install/localization:/home/agv/agv_ws/install/odom_fusion:/home/agv/agv_ws/install/odom_calibration:/home/agv/agv_ws/install/agv_manager:/home/agv/agv_ws/install/agv_console:/home/agv/agv_ws/install/navigation:/home/agv/agv_ws/install/mobile_server:/home/agv/agv_ws/install/mapping:/home/agv/agv_ws/install/map_editor:/home/agv/agv_ws/install/imu_calibration:/home/agv/agv_ws/install/hokuyo_bringup:/home/agv/agv_ws/install/description:/home/agv/agv_ws/install/agv_recovery:/home/agv/agv_ws/install/agv_motion_health:/home/agv/agv_ws/install/agv_local_planner:/home/agv/agv_ws/install/agv_collision_monitor:/home/agv/agv_ws/install/agv_nav_msgs:/home/agv/agv_ws/install/agv_nav_core:/opt/ros/jazzy
ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
ROS_DISTRO=jazzy
ROS_DOMAIN_ID=42
ROS_PYTHON_VERSION=3
ROS_VERSION=2
```

### Sürümler

```text
ros-jazzy-fastcdr 2.2.8-1noble.20260901.205404
ros-jazzy-fastrtps 2.14.7-1noble.20260911.035053
ros-jazzy-fastrtps-cmake-module 3.6.4-1noble.20260603.150331
ros-jazzy-rclcpp 28.1.22-1noble.20260911.105434
ros-jazzy-rclcpp-lifecycle 28.1.22-1noble.20260912.162427
ros-jazzy-rmw-fastrtps-cpp 8.4.4-1noble.20260911.100940
ros-jazzy-rmw-fastrtps-shared-cpp 8.4.4-1noble.20260911.095823
ros-jazzy-twist-mux 4.5.0-1noble.20260912.170228
ros-jazzy-twist-mux-msgs 3.0.1-3noble.20260911.054027
7.0.0-44-generic
```

### Ağ

```text
lo               UNKNOWN        127.0.0.1/8 ::1/128 
enp1s0           DOWN           
enp0s31f6        UP             192.168.1.14/24 fe80::a45f:6d48:4f53:c650/64 
default via 192.168.1.2 dev enp0s31f6 proto static metric 100 
192.168.1.0/24 dev enp0s31f6 proto kernel scope link src 192.168.1.14 metric 100 
3:	enp0s31f6
	link  01:00:5e:00:00:01
	link  33:33:00:00:00:01
	link  33:33:00:00:00:fb
	link  33:33:ff:53:c6:50
	link  01:00:5e:00:00:fb
	link  01:00:5e:7f:00:01
	inet  239.255.0.1 users 32
	inet  224.0.0.251
	inet  224.0.0.1
	inet6 ff02::1:ff53:c650
	inet6 ff02::fb
	inet6 ff02::1
	inet6 ff01::1
```

### Yönetici günlüğü 00:05:40 - 00:06:35 (harita değişimi)

```text
[INFO] [1796677548.893414580] [agv_manager]: asansor: asansor gorevi bitti ()
[INFO] [1796677548.897305485] [agv_manager]: asansor gorevi bitti (basari=True): asansor gorevi bitti
[INFO] [1796677548.900941688] [agv_manager]: alan modu: istenen NORMAL, onayli PIVOT, tavan 0.00 m/s (otonom surus yok); hiz 0.04 m/s, donus -0.02 rad/s
[INFO] [1796677550.097775966] [agv_manager]: alan modu: istenen NORMAL, onayli NORMAL, tavan 0.60 m/s (otonom surus yok); hiz 0.00 m/s, donus 0.00 rad/s
[WARN] [1796677550.794351925] [agv_manager]: yerel arama: uyum %48 -> %50 (dx=+0.00, dy=-0.05, dyaw=+0 derece); poz degismedi
[INFO] [1796677550.795648836] [agv_manager]: konum kontrolu: uyum %48, dogru
[WARN] [1796677571.190215898] [agv_manager]: navigation: SLEEPING -> STARTING
[ERROR] [1796677576.704427486] [agv_manager]: detour: ana surec bitti, asili kalan surecler zorla kapatiliyor
[ERROR] [1796677576.705426386] [agv_manager]: detour: ana surec bitti, asili kalan surecler zorla kapatiliyor
[WARN] [1796677576.808187656] [agv_manager]: detour: SLEEPING -> STARTING
[WARN] [1796677576.907897536] [agv_manager]: detour: STARTING -> RUNNING
[INFO] [1796677580.396725242] [agv_manager]: navigasyon yoneticisi: STARTUP
[WARN] [1796677585.092697769] [agv_manager]: navigation: STARTING -> RUNNING
[INFO] [1796677589.358165181] [agv_manager]: gorev: DONE -> PLAN (yeni hedef)
[INFO] [1796677589.392256717] [agv_manager]: alan modu: istenen NORMAL, onayli NORMAL, tavan 0.60 m/s (normal surus); hiz 0.00 m/s, donus 0.00 rad/s
[INFO] [1796677589.649888353] [agv_manager]: gorev: PLAN -> FOLLOW (yol izleniyor)
[INFO] [1796677589.892357943] [agv_manager]: alan modu: istenen PIVOT, onayli NORMAL, tavan 0.60 m/s (yerinde donus); hiz 0.00 m/s, donus 0.00 rad/s
[INFO] [1796677591.090807920] [agv_manager]: alan modu: istenen PIVOT, onayli PIVOT, tavan 0.00 m/s (yerinde donus); hiz 0.00 m/s, donus 0.00 rad/s
```

### Sürücü günlüğü (son 40 satır)

```text
[INFO] [1796675658.023811979] [roboteq_driver]: roboteq_driver on /dev/agv_motor_driver: wheel r=0.0993 m, track=0.518 m, gear=15.000, 61440 counts/wheel rev, max motor 1450 rpm (1.01 m/s)
[INFO] [1796675658.913637852] [roboteq_driver]: controller link up, telemetry: stream
[WARN] [1796675702.463847138] [roboteq_driver]: cmd_vel timeout, stopping
[WARN] [1796675759.204350541] [roboteq_driver]: cmd_vel timeout, stopping
[WARN] [1796675845.187023494] [roboteq_driver]: cmd_vel timeout, stopping
[WARN] [1796676112.707390446] [roboteq_driver]: cmd_vel timeout, stopping
[WARN] [1796676199.267652466] [roboteq_driver]: cmd_vel timeout, stopping
[WARN] [1796676305.505146802] [roboteq_driver]: cmd_vel timeout, stopping
[WARN] [1796676310.636881194] [roboteq_driver]: cmd_vel timeout, stopping
[WARN] [1796676352.608657411] [roboteq_driver]: cmd_vel timeout, stopping
[WARN] [1796676373.993934780] [roboteq_driver]: cmd_vel timeout, stopping
[WARN] [1796676632.993337022] [roboteq_driver]: encoder telemetry stalled, restarting it
[WARN] [1796676634.978270074] [roboteq_driver]: no stream data from the controller, falling back to polling
[WARN] [1796676635.542216433] [roboteq_driver]: controller link lost: encoder telemetry timeout
[INFO] [1796676637.399405722] [roboteq_driver]: controller link up, telemetry: stream
[WARN] [1796677326.090896705] [roboteq_driver]: cmd_vel timeout, stopping
[ERROR] [1796677360.224624829] [roboteq_driver]: controller fault flags 0x4: UnderVoltage 
[WARN] [1796677360.729299825] [roboteq_driver]: encoder telemetry stalled, restarting it
[WARN] [1796677362.712784079] [roboteq_driver]: no stream data from the controller, falling back to polling
[WARN] [1796677363.281954884] [roboteq_driver]: controller link lost: encoder telemetry timeout
[INFO] [1796677365.505873027] [roboteq_driver]: controller link up, telemetry: stream
[WARN] [1796677378.046820783] [roboteq_driver]: cmd_vel timeout, stopping
[WARN] [1796677382.985102394] [roboteq_driver]: cmd_vel timeout, stopping
[WARN] [1796677416.484835312] [roboteq_driver]: cmd_vel timeout, stopping
[WARN] [1796677463.003889484] [roboteq_driver]: cmd_vel timeout, stopping
[WARN] [1796677501.228584159] [roboteq_driver]: cmd_vel timeout, stopping
[WARN] [1796677549.587210043] [roboteq_driver]: cmd_vel timeout, stopping
[WARN] [1796677550.004739430] [roboteq_driver]: cmd_vel timeout, stopping
```

### launch.log 2026-12-07-23-46-17-253487-agv-bolt-71434 (00:05:40 sonrası)

```text
1796677566.4758675 [WARNING] [launch]: user interrupted with ctrl-c (SIGINT)
1796677566.6846528 [INFO] [lifecycle_manager-15]: sending signal 'SIGINT' to process[lifecycle_manager-15]
1796677566.7264092 [INFO] [lifecycle_manager-14]: sending signal 'SIGINT' to process[lifecycle_manager-14]
1796677566.7542582 [INFO] [lifecycle_manager-13]: sending signal 'SIGINT' to process[lifecycle_manager-13]
1796677566.7667241 [INFO] [agv_motion_health-12]: sending signal 'SIGINT' to process[agv_motion_health-12]
1796677566.7833316 [INFO] [agv_recovery-11]: sending signal 'SIGINT' to process[agv_recovery-11]
1796677566.7939091 [INFO] [agv_collision_monitor-10]: sending signal 'SIGINT' to process[agv_collision_monitor-10]
1796677566.8037670 [INFO] [controller_server-9]: sending signal 'SIGINT' to process[controller_server-9]
1796677566.8089380 [INFO] [costmap_filter_info_server-8]: sending signal 'SIGINT' to process[costmap_filter_info_server-8]
1796677566.8242474 [INFO] [costmap_filter_info_server-7]: sending signal 'SIGINT' to process[costmap_filter_info_server-7]
1796677566.8293955 [INFO] [map_server-6]: sending signal 'SIGINT' to process[map_server-6]
1796677566.8343010 [INFO] [costmap_filter_info_server-5]: sending signal 'SIGINT' to process[costmap_filter_info_server-5]
1796677566.8392448 [INFO] [map_server-4]: sending signal 'SIGINT' to process[map_server-4]
1796677566.8442302 [INFO] [planner_server-3]: sending signal 'SIGINT' to process[planner_server-3]
1796677566.8551071 [INFO] [amcl-2]: sending signal 'SIGINT' to process[amcl-2]
1796677566.8597534 [INFO] [map_server-1]: sending signal 'SIGINT' to process[map_server-1]
1796677566.8648057 [ERROR] [costmap_filter_info_server-7]: process has died [pid 71467, exit code -2, cmd '/opt/ros/jazzy/lib/nav2_map_server/costmap_filter_info_server --ros-args -r __node:=speed_costmap_filter_info_server --params-file /tmp/agv_nav2_params_cnybatie.yaml --params-file /tmp/launch_p
1796677566.8794312 [ERROR] [costmap_filter_info_server-8]: process has died [pid 71468, exit code -2, cmd '/opt/ros/jazzy/lib/nav2_map_server/costmap_filter_info_server --ros-args -r __node:=slow_cost_filter_info_server --params-file /tmp/agv_nav2_params_cnybatie.yaml --params-file /tmp/launch_param
1796677566.8796730 [ERROR] [costmap_filter_info_server-5]: process has died [pid 71465, exit code -2, cmd '/opt/ros/jazzy/lib/nav2_map_server/costmap_filter_info_server --ros-args -r __node:=keepout_costmap_filter_info_server --params-file /tmp/agv_nav2_params_cnybatie.yaml --params-file /tmp/launch
1796677568.8341422 [INFO] [agv_motion_health-12]: process has finished cleanly [pid 71472]
1796677568.8909929 [INFO] [map_server-6]: process has finished cleanly [pid 71466]
1796677568.9187214 [INFO] [map_server-1]: process has finished cleanly [pid 71461]
1796677568.9803488 [INFO] [lifecycle_manager-13]: process has finished cleanly [pid 71473]
1796677568.9996173 [INFO] [map_server-4]: process has finished cleanly [pid 71464]
1796677569.2452552 [INFO] [agv_recovery-11]: process has finished cleanly [pid 71471]
1796677569.2566991 [INFO] [lifecycle_manager-15]: process has finished cleanly [pid 71475]
1796677569.6095932 [INFO] [controller_server-9]: process has finished cleanly [pid 71469]
1796677569.7057555 [INFO] [planner_server-3]: process has finished cleanly [pid 71463]
1796677571.0085750 [INFO] [amcl-2]: process has finished cleanly [pid 71462]
1796677571.0731578 [INFO] [lifecycle_manager-14]: process has finished cleanly [pid 71474]
1796677571.0838737 [INFO] [agv_collision_monitor-10]: process has finished cleanly [pid 71470]
```

### launch.log 2026-12-08-00-06-11-858922-agv-bolt-79167 (00:05:40 sonrası)

```text
1796677572.2446470 [INFO] [map_server-1]: process started with pid [79171]
1796677572.2449543 [INFO] [amcl-2]: process started with pid [79172]
1796677572.2451549 [INFO] [planner_server-3]: process started with pid [79173]
1796677572.2453210 [INFO] [map_server-4]: process started with pid [79174]
1796677572.2454710 [INFO] [costmap_filter_info_server-5]: process started with pid [79175]
1796677572.2455993 [INFO] [map_server-6]: process started with pid [79176]
1796677572.2457221 [INFO] [costmap_filter_info_server-7]: process started with pid [79177]
1796677572.2458403 [INFO] [costmap_filter_info_server-8]: process started with pid [79178]
1796677572.2459712 [INFO] [controller_server-9]: process started with pid [79183]
1796677572.2461233 [INFO] [agv_collision_monitor-10]: process started with pid [79184]
1796677572.2462566 [INFO] [agv_recovery-11]: process started with pid [79187]
1796677572.2655520 [INFO] [agv_motion_health-12]: process started with pid [79189]
1796677572.2658458 [INFO] [lifecycle_manager-13]: process started with pid [79190]
1796677572.2660458 [INFO] [lifecycle_manager-14]: process started with pid [79194]
1796677572.2662106 [INFO] [lifecycle_manager-15]: process started with pid [79195]
```

### launch.log 2026-12-07-23-46-17-077632-agv-bolt-71433 (00:05:40 sonrası)

```text
1796677566.4755507 [WARNING] [launch]: user interrupted with ctrl-c (SIGINT)
1796677566.4773073 [INFO] [planner_server-1]: sending signal 'SIGINT' to process[planner_server-1]
1796677571.4802630 [ERROR] [planner_server-1]: process[planner_server-1] failed to terminate '5' seconds after receiving 'SIGINT', escalating to 'SIGTERM'
1796677571.4811978 [INFO] [planner_server-1]: sending signal 'SIGTERM' to process[planner_server-1]
1796677576.4830160 [ERROR] [planner_server-1]: process[planner_server-1] failed to terminate '10.0' seconds after receiving 'SIGTERM', escalating to 'SIGKILL'
1796677576.4835520 [INFO] [planner_server-1]: sending signal 'SIGKILL' to process[planner_server-1]
```

### launch.log 2026-12-08-00-06-19-979458-agv-bolt-79437 (00:05:40 sonrası)

```text
1796677580.1968021 [INFO] [planner_server-1]: process started with pid [79456]
```

### Günlüklerde Fast DDS paylaşımlı bellek hataları

```text
yok
```

### tmux çıktısı

```text
autonomy: 1 windows (created Mon Dec  7 23:34:13 2026)
console: 1 windows (created Mon Dec  7 23:34:37 2026)
[agv_manager-2] [roboteq_node-1] [WARN] [1796677416.484835312] [roboteq_driver]:
[agv_manager-2] [roboteq_node-1] [WARN] [1796677463.003889484] [roboteq_driver]:
[agv_manager-2] [roboteq_node-1] [WARN] [1796677501.228584159] [roboteq_driver]:
[agv_manager-2] [roboteq_node-1] [WARN] [1796677549.587210043] [roboteq_driver]:
[agv_manager-2] [roboteq_node-1] [WARN] [1796677550.004739430] [roboteq_driver]:
[agv_manager-2] [ERROR] [elevator_executor-1]: process has died [pid 76928, exit
[agv_manager-2] [ERROR] [costmap_filter_info_server-7]: process has died [pid 71
[agv_manager-2] [ERROR] [costmap_filter_info_server-8]: process has died [pid 71
[agv_manager-2] [ERROR] [costmap_filter_info_server-5]: process has died [pid 71
bitti, asili kalan surecler zorla kapatiliyor
bitti, asili kalan surecler zorla kapatiliyor
```

### Sistem günlüğü 00:05 - 00:07

```text
Dec 08 00:06:39 agv-bolt iio-sensor-prox[875]: Failed to open 'iio:device0' at /dev/iio:device0: Device or resource busy
Dec 08 00:06:40 agv-bolt iio-sensor-prox[875]: Failed to open 'iio:device0' at /dev/iio:device0: Device or resource busy
Dec 08 00:06:41 agv-bolt iio-sensor-prox[875]: Failed to open 'iio:device0' at /dev/iio:device0: Device or resource busy
Dec 08 00:06:41 agv-bolt iio-sensor-prox[875]: Failed to open 'iio:device0' at /dev/iio:device0: Device or resource busy
Dec 08 00:06:42 agv-bolt iio-sensor-prox[875]: Failed to open 'iio:device0' at /dev/iio:device0: Device or resource busy
Dec 08 00:06:43 agv-bolt iio-sensor-prox[875]: Failed to open 'iio:device0' at /dev/iio:device0: Device or resource busy
Dec 08 00:06:43 agv-bolt iio-sensor-prox[875]: Failed to open 'iio:device0' at /dev/iio:device0: Device or resource busy
Dec 08 00:06:44 agv-bolt iio-sensor-prox[875]: Failed to open 'iio:device0' at /dev/iio:device0: Device or resource busy
Dec 08 00:06:45 agv-bolt iio-sensor-prox[875]: Failed to open 'iio:device0' at /dev/iio:device0: Device or resource busy
Dec 08 00:06:45 agv-bolt iio-sensor-prox[875]: Failed to open 'iio:device0' at /dev/iio:device0: Device or resource busy
Dec 08 00:06:46 agv-bolt iio-sensor-prox[875]: Failed to open 'iio:device0' at /dev/iio:device0: Device or resource busy
Dec 08 00:06:47 agv-bolt iio-sensor-prox[875]: Failed to open 'iio:device0' at /dev/iio:device0: Device or resource busy
Dec 08 00:06:48 agv-bolt iio-sensor-prox[875]: Failed to open 'iio:device0' at /dev/iio:device0: Device or resource busy
Dec 08 00:06:48 agv-bolt iio-sensor-prox[875]: Failed to open 'iio:device0' at /dev/iio:device0: Device or resource busy
Dec 08 00:06:49 agv-bolt iio-sensor-prox[875]: Failed to open 'iio:device0' at /dev/iio:device0: Device or resource busy
Dec 08 00:06:50 agv-bolt iio-sensor-prox[875]: Failed to open 'iio:device0' at /dev/iio:device0: Device or resource busy
Dec 08 00:06:50 agv-bolt iio-sensor-prox[875]: Failed to open 'iio:device0' at /dev/iio:device0: Device or resource busy
Dec 08 00:06:51 agv-bolt iio-sensor-prox[875]: Failed to open 'iio:device0' at /dev/iio:device0: Device or resource busy
Dec 08 00:06:52 agv-bolt iio-sensor-prox[875]: Failed to open 'iio:device0' at /dev/iio:device0: Device or resource busy
Dec 08 00:06:52 agv-bolt iio-sensor-prox[875]: Failed to open 'iio:device0' at /dev/iio:device0: Device or resource busy
Dec 08 00:06:53 agv-bolt iio-sensor-prox[875]: Failed to open 'iio:device0' at /dev/iio:device0: Device or resource busy
Dec 08 00:06:54 agv-bolt iio-sensor-prox[875]: Failed to open 'iio:device0' at /dev/iio:device0: Device or resource busy
Dec 08 00:06:55 agv-bolt iio-sensor-prox[875]: Failed to open 'iio:device0' at /dev/iio:device0: Device or resource busy
Dec 08 00:06:55 agv-bolt iio-sensor-prox[875]: Failed to open 'iio:device0' at /dev/iio:device0: Device or resource busy
Dec 08 00:06:56 agv-bolt iio-sensor-prox[875]: Failed to open 'iio:device0' at /dev/iio:device0: Device or resource busy
Dec 08 00:06:57 agv-bolt iio-sensor-prox[875]: Failed to open 'iio:device0' at /dev/iio:device0: Device or resource busy
Dec 08 00:06:57 agv-bolt iio-sensor-prox[875]: Failed to open 'iio:device0' at /dev/iio:device0: Device or resource busy
Dec 08 00:06:58 agv-bolt iio-sensor-prox[875]: Failed to open 'iio:device0' at /dev/iio:device0: Device or resource busy
Dec 08 00:06:59 agv-bolt iio-sensor-prox[875]: Failed to open 'iio:device0' at /dev/iio:device0: Device or resource busy
Dec 08 00:06:59 agv-bolt iio-sensor-prox[875]: Failed to open 'iio:device0' at /dev/iio:device0: Device or resource busy
Dec 07 23:33:30 agv-bolt kernel: hid-sensor-hub 0003:8086:0B5C.0001: No report with id 0xffffffff found
Dec 07 23:33:30 agv-bolt kernel: hid-sensor-hub 0003:8086:0B5C.0001: No report with id 0xffffffff found
Dec 07 23:34:18 agv-bolt kernel: hid-sensor-hub 0003:8086:0B5C.0001: No report with id 0xffffffff found
Dec 07 23:34:18 agv-bolt kernel: hid-sensor-hub 0003:8086:0B5C.0001: No report with id 0xffffffff found
Dec 08 00:00:00 agv-bolt kernel: audit: type=1400 audit(1796677200.876:164): apparmor="DENIED" operation="capable" class="cap" profile="/usr/sbin/cupsd" pid=76590 comm="cupsd" capability=12  capname="net_admin"
Dec 08 00:00:57 agv-bolt kernel: audit: type=1400 audit(1796677257.020:165): apparmor="DENIED" operation="open" class="file" profile="snap.firmware-updater.firmware-notifier" name="/proc/sys/vm/max_map_count" pid=76891 comm="firmware-notifi" requested_mask="r" denied_mask="r" fsuid=1000 ouid=0
```

### ros2 node list (yeni katılımcı)

```text
WARNING: Be aware that there are nodes in the graph that share an exact name, which can have unintended side effects.
/agv_collision_monitor
/agv_console
/agv_manager
/agv_motion_health
/agv_recovery
/amcl
/camera/camera
/controller_server
/detour/detour_planner
/detour/global_costmap/global_costmap
/ekf_filter_node
/gamepad_udp_sender
/global_costmap/global_costmap
/imu_preprocess
/keepout_costmap_filter_info_server
/keepout_filter_mask_server
/lifecycle_manager_filters
/lifecycle_manager_localization
/lifecycle_manager_navigation
/local_costmap/local_costmap
/map_server
/mobile_server
/planner_server
/plc_driver
/robot_state_publisher
/scan_body_filter
/scan_body_filter
/slip_gate
/slow_cost_filter_info_server
/speed_costmap_filter_info_server
/speed_filter_mask_server
/transform_listener_impl_57584d669050
/transform_listener_impl_5a1e43706480
/transform_listener_impl_5edeaaaddfd0
/transform_listener_impl_5fdee10c84b0
/transform_listener_impl_6120f30492d0
/transform_listener_impl_621d866ec410
/transform_listener_impl_63e05ceaec38
/twist_mux
/udp_teleop
/urg_node
```

### ros2 topic info -v /cmd_vel

```text
Type: geometry_msgs/msg/Twist
Publisher count: 1
Node name: twist_mux
Node namespace: /
Endpoint type: PUBLISHER
  Reliability: RELIABLE
Subscription count: 1
Node name: agv_motion_health
Node namespace: /
Endpoint type: SUBSCRIPTION
  Reliability: RELIABLE
```

### ros2 topic info -v /wheel_odom

```text
Type: nav_msgs/msg/Odometry
Publisher count: 0
Subscription count: 6
Node name: agv_recovery
Node namespace: /
Endpoint type: SUBSCRIPTION
  Reliability: BEST_EFFORT
Node name: agv_motion_health
Node namespace: /
Endpoint type: SUBSCRIPTION
  Reliability: RELIABLE
Node name: agv_console
Node namespace: /
Endpoint type: SUBSCRIPTION
  Reliability: BEST_EFFORT
Node name: agv_manager
Node namespace: /
Endpoint type: SUBSCRIPTION
  Reliability: BEST_EFFORT
Node name: slip_gate
Node namespace: /
Endpoint type: SUBSCRIPTION
  Reliability: RELIABLE
Node name: imu_preprocess
Node namespace: /
Endpoint type: SUBSCRIPTION
  Reliability: RELIABLE
```

### ros2 topic info -v /ramp_override

```text
Type: std_msgs/msg/Float64
Publisher count: 1
Node name: agv_recovery
Node namespace: /
Endpoint type: PUBLISHER
  Reliability: RELIABLE
Subscription count: 0
```

### ros2 topic info -v /diagnostics

```text
Type: diagnostic_msgs/msg/DiagnosticArray
Publisher count: 7
Node name: twist_mux
Node namespace: /
Endpoint type: PUBLISHER
  Reliability: RELIABLE
Node name: urg_node
Node namespace: /
Endpoint type: PUBLISHER
  Reliability: RELIABLE
Node name: scan_body_filter
Node namespace: /
Endpoint type: PUBLISHER
  Reliability: RELIABLE
Node name: lifecycle_manager_localization
Node namespace: /
Endpoint type: PUBLISHER
  Reliability: RELIABLE
Node name: lifecycle_manager_navigation
Node namespace: /
Endpoint type: PUBLISHER
  Reliability: RELIABLE
Node name: lifecycle_manager_filters
Node namespace: /
Endpoint type: PUBLISHER
  Reliability: RELIABLE
Node name: ekf_filter_node
Node namespace: /
Endpoint type: PUBLISHER
  Reliability: RELIABLE
Subscription count: 0
```

### /wheel_odom/adaptive canlı örnek

```text
A message was lost!!!
	total count change:1
	total count: 1---
A message was lost!!!
	total count change:1
	total count: 2---
A message was lost!!!
	total count change:1
	total count: 3---
header:
  stamp:
    sec: 1796678350
    nanosec: 296495331
  frame_id: odom
child_frame_id: base_link
pose:
  pose:
    position:
      x: 100.76631929139543
      y: -8.46535161539323
      z: 0.0
    orientation:
      x: 0.0
      y: 0.0
      z: 0.269532869795403
      w: 0.9629911900426994
  covariance:
  - 0.001
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.001
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 1000000.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 1000000.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 1000000.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.01
twist:
  twist:
    linear:
      x: 0.0
      y: 0.0
      z: 0.0
    angular:
      x: 0.0
      y: 0.0
      z: 0.0
  covariance:
  - 0.001
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 1000000.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 1000000.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 1000000.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 1000000.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.0
  - 0.01
---
```
