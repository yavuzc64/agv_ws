#!/usr/bin/env bash
# Haritalamayi robot PC'de tmux icinde calistirir; SSH kopsa da surer.
# Kullanim: mapping_ctl.sh start [resume=latest|<yol>] [speed=0.30] [save_interval=60.0]
#           mapping_ctl.sh stop | status | save | attach | logs
# Uzaktan: ssh robot ~/agv_ws/scripts/mapping_ctl.sh start
set -u

SESSION=mapping
WORKSPACE="${AGV_WS:-$HOME/agv_ws}"
DOMAIN="${ROS_DOMAIN_ID:-42}"
STOP_WAIT_S=40  # slam_toolbox Ctrl+C ile ~15 sn'de kapanir; pay birakildi
LOG_DIR="$WORKSPACE/test_logs/mapping"

has_session() { tmux has-session -t "$SESSION" 2>/dev/null; }

ros_env() {
  # Kaynak komutu tek yerde; hem launch hem kayit servisi ayni ortami kullanir.
  echo "export ROS_DOMAIN_ID=$DOMAIN; source /opt/ros/jazzy/setup.bash; source $WORKSPACE/install/setup.bash"
}

save_map() {
  bash -c "$(ros_env); timeout 10 ros2 service call /mapping/save std_srvs/srv/Trigger" 2>&1 | tail -1
}

do_start() {
  has_session && { echo "zaten calisiyor (status/attach/stop)"; exit 1; }
  local resume="" speed="0.30" interval="60.0" arg
  for arg in "$@"; do
    case "$arg" in
      resume=*) resume="${arg#resume=}" ;;
      speed=*) speed="${arg#speed=}" ;;
      save_interval=*) interval="${arg#save_interval=}" ;;
      *) echo "bilinmeyen arguman: $arg"; exit 2 ;;
    esac
  done
  # Bos deger "resume:=" olarak gecerse ros2 launch argumani reddeder; yalniz doluysa eklenir.
  local resume_arg=""
  [ -n "$resume" ] && resume_arg="resume:=$resume"
  local cmd="${MAPPING_CMD:-ros2 launch bringup full_stack.launch.py localization:=true normal_speed:=$speed boost_factor:=1.0 save_interval:=$interval $resume_arg}"
  mkdir -p "$LOG_DIR"
  local log="$LOG_DIR/$(date +%Y-%m-%d_%H%M%S).log"
  tmux new-session -d -s "$SESSION" bash -c "$(ros_env); $cmd"
  tmux pipe-pane -t "$SESSION" "cat >> $log"
  echo "baslatildi: oturum '$SESSION', log $log"
  echo "motor surucusu acildi: e-stop elde; surus R1 ile acilir (kapali baslar)"
}

do_stop() {
  has_session || { echo "calismiyor"; exit 0; }
  echo "son kayit: $(save_map)"
  tmux send-keys -t "$SESSION" C-c
  local waited=0
  while has_session && [ "$waited" -lt "$STOP_WAIT_S" ]; do sleep 1; waited=$((waited + 1)); done
  if has_session; then
    echo "$STOP_WAIT_S sn icinde kapanmadi; 'attach' ile bak, gerekirse: tmux kill-session -t $SESSION"
    exit 1
  fi
  echo "durduruldu"
}

case "${1:-}" in
  start) shift; do_start "$@" ;;
  stop) do_stop ;;
  status) has_session && echo "calisiyor" || echo "calismiyor" ;;
  save) has_session && save_map || echo "calismiyor" ;;
  attach) tmux attach -t "$SESSION" ;;
  logs) tail -n 40 "$(ls -t "$LOG_DIR"/*.log 2>/dev/null | head -1)" ;;
  *) echo "kullanim: $0 start [resume=..] [speed=..] [save_interval=..] | stop | status | save | attach | logs"; exit 2 ;;
esac
