# Etkin haritanin adres tablosu (/agv_manager/addresses, transient_local). Harita yeniden
# yuklenince (reload_map) yeniden yayinlanir. Yayinlayan: agv_manager.

std_msgs/Header header
string map_id
string floor
agv_nav_msgs/Address[] addresses
