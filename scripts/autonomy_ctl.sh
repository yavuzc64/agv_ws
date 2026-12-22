#!/usr/bin/env bash
# Otonomiyi, agv_console web arayuzunu ve istenirse asansor senaryosunu robot PC'de tmux icinde calistirir; SSH kopsa da surer.
# Kullanim: autonomy_ctl.sh start | stop | status | attach | logs
#           autonomy_ctl.sh elevator-start | elevator-stop | elevator-status | elevator-attach | elevator-logs
# Uzaktan: ssh robot ~/agv_ws/scripts/autonomy_ctl.sh start
#           autonomy_ctl.sh exit-start   (on odadan cikis senaryosu; 'elevator' oturumu, MOTOR SURER)
#           autonomy_ctl.sh roundtrip-start   (oda kapisindan gir, yerinde don, cik; navigasyonsuz; MOTOR SURER)
#           autonomy_ctl.sh console-start [port=8090] | console-stop | console-status | console-attach | console-logs
# Konsol: tarayicidan http://<robot-ip>:<port>/ ; komutlari robotu SURER (e-stop elde).
# Senaryo MOTOR SURER: robotu izleyen biri ve e-stop elde olmali; once otonomi IDLE olmali.
set -u

WORKSPACE="${AGV_WS:-$HOME/agv_ws}"
DOMAIN="${ROS_DOMAIN_ID:-42}"
STOP_WAIT_S=40  # manager cocuk surecleri SIGINT ile sirayla kapatir; pay birakildi
LOG_DIR="$WORKSPACE/test_logs/autonomy"
AUTONOMY_SESSION=autonomy
ELEVATOR_SESSION=elevator
CONSOLE_SESSION=console
CONSOLE_PORT=8090

has_session() { tmux has-session -t "$1" 2>/dev/null; }

ros_env() {
  # Kaynak komutu tek yerde; iki oturum ayni ortami kullanir.
  echo "export ROS_DOMAIN_ID=$DOMAIN; source /opt/ros/jazzy/setup.bash; source $WORKSPACE/install/setup.bash"
}

start_session() {
  local session="$1" cmd="$2"
  has_session "$session" && { echo "zaten calisiyor: $session (status/attach/stop)"; exit 1; }
  mkdir -p "$LOG_DIR"
  local log="$LOG_DIR/${session}_$(date +%Y-%m-%d_%H%M%S).log"
  tmux new-session -d -s "$session" bash -c "$(ros_env); $cmd"
  tmux pipe-pane -t "$session" "cat >> $log"
  echo "baslatildi: oturum '$session', log $log"
}

stop_session() {
  local session="$1"
  has_session "$session" || { echo "calismiyor: $session"; return 0; }
  tmux send-keys -t "$session" C-c
  local waited=0
  while has_session "$session" && [ "$waited" -lt "$STOP_WAIT_S" ]; do sleep 1; waited=$((waited + 1)); done
  if has_session "$session"; then
    echo "$STOP_WAIT_S sn icinde kapanmadi; 'attach' ile bak, gerekirse: tmux kill-session -t $session"
    exit 1
  fi
  echo "durduruldu: $session"
}

show_status() { has_session "$1" && echo "calisiyor" || echo "calismiyor"; }
show_logs() { tail -n 40 "$(ls -t "$LOG_DIR"/"$1"_*.log 2>/dev/null | head -1)"; }

case "${1:-}" in
  start) start_session "$AUTONOMY_SESSION" "ros2 launch bringup autonomy.launch.py" ;;
  stop) stop_session "$ELEVATOR_SESSION"; stop_session "$AUTONOMY_SESSION" ;;
  status) show_status "$AUTONOMY_SESSION" ;;
  attach) tmux attach -t "$AUTONOMY_SESSION" ;;
  logs) show_logs "$AUTONOMY_SESSION" ;;
  elevator-start)
    has_session "$AUTONOMY_SESSION" || { echo "once otonomiyi baslat: $0 start"; exit 1; }
    start_session "$ELEVATOR_SESSION" "ros2 launch agv_manager elevator_scenario.launch.py" ;;
  exit-start)
    has_session "$AUTONOMY_SESSION" || { echo "once otonomiyi baslat: $0 start"; exit 1; }
    start_session "$ELEVATOR_SESSION" "ros2 launch agv_manager elevator_scenario.launch.py scenario:=exit_room" ;;
  roundtrip-start)
    has_session "$AUTONOMY_SESSION" || { echo "once otonomiyi baslat: $0 start"; exit 1; }
    start_session "$ELEVATOR_SESSION" "ros2 launch agv_manager elevator_scenario.launch.py scenario:=round_trip" ;;
  elevator-stop) stop_session "$ELEVATOR_SESSION" ;;
  elevator-status) show_status "$ELEVATOR_SESSION" ;;
  elevator-attach) tmux attach -t "$ELEVATOR_SESSION" ;;
  elevator-logs) show_logs "$ELEVATOR_SESSION" ;;
  console-start)
    [ -n "${2:-}" ] && CONSOLE_PORT="${2#port=}"
    start_session "$CONSOLE_SESSION" "ros2 launch agv_console agv_console.launch.py port:=$CONSOLE_PORT"
    echo "konsol: http://<robot-ip>:$CONSOLE_PORT/" ;;
  console-stop) stop_session "$CONSOLE_SESSION" ;;
  console-status) show_status "$CONSOLE_SESSION" ;;
  console-attach) tmux attach -t "$CONSOLE_SESSION" ;;
  console-logs) show_logs "$CONSOLE_SESSION" ;;
  *) echo "kullanim: $0 start|stop|status|attach|logs | elevator-start|stop|status|attach|logs | console-start [port=N]|stop|status|attach|logs"; exit 2 ;;
esac
