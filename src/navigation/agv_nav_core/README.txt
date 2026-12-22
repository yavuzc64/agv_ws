agv_nav_core

BLUF: Navigasyon düğümlerinin ortak matematiği; ROS'tan bağımsız C++ kütüphanesi. Planlayıcı,
monitör, motion_health ve recovery buna bağlanır; düğüm içermez.
Tasarım: docs/CustomNav/local_planner_design.md. Durum: planlayıcı ve monitör üzerinden sahada.

HIZLI BAŞLANGIÇ
  colcon build --symlink-install --packages-select agv_nav_core
  colcon test --packages-select agv_nav_core && colcon test-result --verbose

ARAYÜZ (include/agv_nav_core/)
  types.hpp             Point2D, Pose2D, Twist2D, Polygon, Box, MotionLimits
  geometry.hpp          açı sarma, çerçeve dönüşümü, nokta-çokgen, çember-doğru parçası, gövde payı
  path_handler.hpp      yay uzunluğu, pencereli en yakın nokta, robot çerçevesinde ufuk (tasarım 4.2)
  pure_pursuit.hpp      lookahead mesafesi ve noktası, eğrilik, yön hatası; geri sürüş dahil (4.3)
  speed_envelope.hpp    fren zarfı, eğrilik hız sınırı, "en küçüğü al" (4.4, 4.5)
  pivot_controller.hpp  karekök profilli yerinde dönüş (4.6)
  slew_limiter.hpp      ivme sınırı, eğriliği koruyan teker doygunluğu (4.1, 4.7)
  tracking_fsm.hpp      yola dön, otur, izle, fren, hedefe dön durum makinesi (4.9)
  arc_collision.hpp     kapalı form çarpışma süresi, k. en küçük değer (5.3)
  velocity_scaler.hpp   azami ölçek kanunu ve histerezisli ölçek yöneticisi (5.4, 5.7)
  scan_conversion.hpp   tarama -> base_link noktaları (ters monte lidar dahil)
  scan_shift.hpp        iki tarama arasındaki öteleme (motion_health patinaj, recovery basamak ölçümü)
  cusum.hpp             tek yönlü CUSUM dedektörü (6.3)
  breadcrumb.hpp        iz tamponu ve ters iz (6.4, R2)
  recovery_primitives.hpp   kurtarma merdiveni, açık çevrim manevralar, darbe sınırı (6.4)

TESTLER
  test/unit altında modül başına bir gtest dosyası; ROS ve donanım gerekmez.
  Kapalı form çarpışma süresi rastgele durumlarda kaba kuvvet simülasyonuyla karşılaştırılır.

KISITLAR
  Uzunluklar metre, açılar radyan, hızlar m/s ve rad/s; birim alan adında yazılıdır.
  Gövde çokgeni dışbükey varsayılır. Fonksiyonlar durum tutmaz; durum tutan sınıflar
  PathHandler, TrackingFsm, ScaleGovernor, Cusum ve Breadcrumb'dır.
  agv_ öneki CONVENTIONS §1.1'e bilinçli istisnadır (DECISION_LOG K21).
