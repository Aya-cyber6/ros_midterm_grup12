#!/usr/bin/env bash
set -eo pipefail
cd -- "$(dirname -- "$0")"
ROOT=$PWD
P="$ROOT/src/grup12_final"
ACTION=${1:-help}
shift || true
export PYTHONDONTWRITEBYTECODE=1
export G12_EVIDENCE="$ROOT/evidence"
mkdir -p "$G12_EVIDENCE"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-12}"
export GZ_PARTITION="${GZ_PARTITION:-grup12_$(id -u)}"

tests() {
  PYTHONPATH="$P${PYTHONPATH:+:$PYTHONPATH}" python3 -m unittest discover -s "$P/test" -v
}
case "$ACTION" in
  help|-h|--help)
    echo 'İlk kurulum: bash run.sh setup   |   Güncelleme: bash run.sh build'
    echo 'Rehberli prova: bash run.sh demo'
    echo 'Ayrı adımlar: map, check, tour, manual, save, nav, wrong, reset, box, goals, tf'
    echo 'Tanı: test, topics, doctor, summary, audit'
    echo "Görüntüler ve kayıtlar için report veya collect"
    exit 0 ;;
  test) tests; exit ;;
  summary) exec python3 tools/summary.py "$@" ;;
  audit) exec python3 tools/audit.py ;;
  report) exec python3 tools/append_evidence.py ;;
  collect) exec python3 tools/collect.py ;;
esac
if [[ ! -r /opt/ros/jazzy/setup.bash ]]; then
  echo 'Bu komut Ubuntu içinde ROS 2 Jazzy gerektirir. /opt/ros/jazzy/setup.bash bulunamadı.' >&2
  echo 'Kurulum: https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html' >&2
  exit 2
fi
if [[ -n "$ROS_DISTRO" && "$ROS_DISTRO" != jazzy ]]; then
  echo "Bu terminalde $ROS_DISTRO etkin. Temiz bir Jazzy terminali açın." >&2
  exit 2
fi
source /opt/ros/jazzy/setup.bash
if [[ "$ACTION" == setup ]]; then
  sudo apt-get update
  sudo apt-get install python3-colcon-common-extensions python3-yaml python3-pytest python3-docx \
    ros-jazzy-ros-gz ros-jazzy-rviz2 ros-jazzy-robot-state-publisher \
    ros-jazzy-slam-toolbox ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
    ros-jazzy-rqt-tf-tree ros-jazzy-tf2-tools ros-jazzy-teleop-twist-keyboard
fi
case "$ACTION" in
  doctor)
    printf 'ROS %s / %s / DDS domain %s\n' "$ROS_DISTRO" "$(uname -m)" "$ROS_DOMAIN_ID"
    for x in gz ros2 colcon; do command -v "$x" || echo "$x eksik"; done
    gz sim --versions || true
    for x in ros_gz_bridge ros_gz_sim nav2_amcl nav2_controller dwb_core nav2_navfn_planner slam_toolbox rviz2 rqt_tf_tree; do
      ros2 pkg prefix "$x" || echo "$x eksik"
    done
    [[ -f install/setup.bash ]] && echo 'Derleme dizini mevcut.' || echo 'Önce bash run.sh setup çalıştırın.'
    exit 0 ;;
  setup|build)
    tests
    colcon build --packages-select grup12_final --event-handlers console_direct+
    source install/setup.bash
    ros2 pkg prefix grup12_final
    ros2 launch grup12_final mapping.launch.py --show-args
    ros2 launch grup12_final navigation.launch.py --show-args
    echo 'Derleme bitti. Prova için bash run.sh demo'
    exit 0 ;;
esac
if [[ ! -r install/setup.bash ]]; then echo 'Önce bash run.sh setup çalıştırın.' >&2; exit 2; fi
source install/setup.bash
case "$ACTION" in
  demo) exec python3 tools/demo.py ;;
  map) exec ros2 launch grup12_final mapping.launch.py gui:="${G12_GUI:-true}" rviz:="${G12_RVIZ:-true}" "$@" ;;
  nav) exec ros2 launch grup12_final navigation.launch.py map:="$P/maps/campus.yaml" gui:="${G12_GUI:-true}" rviz:="${G12_RVIZ:-true}" "$@" ;;
  check|tour|wrong|reset|goals) exec ros2 run grup12_final lab "$ACTION" --ros-args -p use_sim_time:=true ;;
  manual) exec ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p use_sim_time:=true -p speed:=0.22 -p turn:=0.5 ;;
  save)
    if ! ros2 node list --no-daemon --spin-time 2 | grep -x '/slam_toolbox' >/dev/null; then
      echo 'SLAM düğümü bulunamadı. Kayıt durduruldu.' >&2; exit 2
    fi
    exec python3 tools/save_map.py ;;
  box)
    if ! ros2 node list --no-daemon --spin-time 2 | grep -x '/amcl' >/dev/null; then
      echo 'Kutu yalnızca navigasyon oturumunda eklenir.' >&2; exit 2
    fi
    read -r X Y Z < <(python3 -c "import yaml;print(*yaml.safe_load(open('src/grup12_final/config/route.yaml'))['box_center'])")
    exec timeout 35s ros2 run ros_gz_sim create -world campus -name red_crate -file "$P/models/new_box.sdf" -x "$X" -y "$Y" -z "$Z" --ros-args -p use_sim_time:=true ;;
  tf) exec ros2 run rqt_tf_tree rqt_tf_tree --ros-args -p use_sim_time:=true ;;
  topics)
    ros2 node list
    ros2 topic list -t
    for x in /clock /scan /odom /truth /map; do
      echo "$x"; timeout 8s ros2 topic echo "$x" --once --no-arr --qos-reliability best_effort || true
    done
    timeout 5s ros2 run tf2_ros tf2_echo map base_link --ros-args -p use_sim_time:=true || true
    exit 0 ;;
  *) echo "Bilinmeyen komut: $ACTION" >&2; exit 2 ;;
esac
