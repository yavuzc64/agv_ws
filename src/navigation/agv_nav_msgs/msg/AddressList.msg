# Etkin haritanin adres tablosu (/agv_manager/addresses, transient_local). Harita yeniden
# yuklenince (reload_map) yeniden yayinlanir. Yayinlayan: agv_manager.
# /agv_manager/all_addresses ayni mesajla butun katlarin adreslerini tasir; map_id ve floor
# o sirada etkin haritadir.

std_msgs/Header header
string map_id
string floor
agv_nav_msgs/Address[] addresses
