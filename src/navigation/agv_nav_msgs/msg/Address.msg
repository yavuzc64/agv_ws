# Haritada isaretli bir varis noktasi (yayinlanmis harita paketinin addresses.yaml kaydi).
# Yayinlayan: agv_manager (AddressList icinde). Okuyanlar: arayuz, tablet.

string id                    # editordeki nokta kimligi
string name                  # gorunen ad
string room                  # oda numarasi (tablet girisi); yoksa bos
string map_id                # adresin ait oldugu harita
string floor                 # adresin ait oldugu kat
geometry_msgs/PoseStamped pose   # map cercevesinde varis pozu
bool terminal                # gorev sonunda donulebilecek nokta
