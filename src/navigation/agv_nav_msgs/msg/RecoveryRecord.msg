# Bir kurtarmanin kaydi: neden, saat ve konum. Yayinlayan: agv_manager (RecoveryHistory icinde).

builtin_interfaces/Time stamp
string reason        # STUCK, BOXED_IN, RELOCALIZE ya da operatorden: turn_around, relocalize_turn, ...
string source        # task (manager basladi) ya da operator (run_recovery)
string map_id        # kurtarma anindaki harita
string floor         # kurtarma anindaki kat
float32 x            # map cercevesinde x [m]; bilinmiyorsa NaN
float32 y            # map cercevesinde y [m]; bilinmiyorsa NaN
float32 yaw          # map cercevesinde yon [rad]; bilinmiyorsa NaN
