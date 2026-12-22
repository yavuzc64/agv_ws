#!/usr/bin/env bash
# USB ile bagli tablete ters port yonlendirmesi (adb reverse) kurar ve ayakta tutar.
# Tablette 127.0.0.1:<port> -> bu bilgisayarda 127.0.0.1:<port>. Wi-Fi gerekmez.
# Yonlendirme kablo cikinca ya da tablet yeniden baslayinca silinir; betik yeniden kurar.
#
# Ortam degiskenleri:
#   AGV_USB_PORTS      yonlendirilecek portlar (varsayilan "8090 8095")
#   AGV_TABLET_SERIAL  yalniz bu cihaz ("adb devices" ilk sutunu); bos ise bagli tum cihazlar
#   AGV_USB_PERIOD     denetim araligi [s] (varsayilan 2)

PORTS="${AGV_USB_PORTS:-8090 8095}"
SERIAL="${AGV_TABLET_SERIAL:-}"
PERIOD="${AGV_USB_PERIOD:-2}"

command -v adb >/dev/null || { echo "adb bulunamadi: sudo apt install adb" >&2; exit 1; }

declare -A last      # cihaz -> son bildirilen durum (gunluge yalniz degisiklik yazilir)

report() {           # report <cihaz> <durum metni>
  [[ "${last[$1]:-}" == "$2" ]] && return
  last[$1]="$2"
  echo "$1: $2"
}

echo "USB baglantisi izleniyor; portlar: $PORTS"
adb start-server >/dev/null 2>&1

while true; do
  declare -A seen=()
  while read -r serial state _; do
    [[ -z "$serial" || ( -n "$SERIAL" && "$serial" != "$SERIAL" ) ]] && continue
    seen[$serial]=1
    case "$state" in
      device)
        active="$(timeout 10 adb -s "$serial" reverse --list 2>/dev/null)"
        ok=1
        for port in $PORTS; do
          grep -qE "tcp:$port tcp:$port([[:space:]]|$)" <<<"$active" && continue
          timeout 10 adb -s "$serial" reverse "tcp:$port" "tcp:$port" >/dev/null || ok=0
        done
        if ((ok)); then report "$serial" "bagli, yonlendirme hazir"
        else report "$serial" "yonlendirme kurulamadi, yeniden denenecek"; fi
        ;;
      unauthorized)
        report "$serial" "yetkisiz: tablet ekraninda 'USB hata ayiklamaya izin ver' onayini verin" ;;
      *)
        report "$serial" "hazir degil ($state)" ;;
    esac
  done < <(timeout 10 adb devices 2>/dev/null | tail -n +2)

  for serial in "${!last[@]}"; do
    if [[ -z "${seen[$serial]:-}" ]]; then
      echo "$serial: baglanti kesildi"
      unset "last[$serial]"
    fi
  done
  unset seen
  sleep "$PERIOD"
done
