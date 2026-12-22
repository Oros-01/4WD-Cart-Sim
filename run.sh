#!/usr/bin/env bash
# =============================================================
# run.sh — единая точка входа.
#
# Использование:
#   MODE=slip    ./run.sh
#   MODE=noslip  ./run.sh
#   MODE=slip MISSION=turn ./run.sh
#   ./run.sh --mode slip --mission straight
#
# Цикл:
#   1. docker compose up --build
#   2. make_missions.py (если миссий нет)
#   3. xacro  ->  results/rover_<mode>.urdf
#   4. calc_refs.py --mode <mode>
#   5. ros2 launch launch/sim.launch.py  (по одной миссии)
#   6. compare.py
#   7. stability.py
# =============================================================
set -euo pipefail

MODE="${MODE:-slip}"
MISSION="${MISSION:-all}"

# --- разбор аргументов командной строки ---
while [[ $# -gt 0 ]]; do
  case "$1" in
    --mode)     MODE="$2"; shift 2 ;;
    --mission)  MISSION="$2"; shift 2 ;;
    -h|--help)
      echo "Usage: [MODE=slip|noslip] [MISSION=straight|turn|curve|slip_test|all] $0"
      echo "       $0 --mode <m> --mission <m>"
      exit 0
      ;;
    *) echo "Unknown arg: $1"; exit 1 ;;
  esac
done

if [[ "$MODE" != "slip" && "$MODE" != "noslip" && "$MODE" != "full" ]]; then
  echo "[run.sh] Некорректный MODE=$MODE (ожидается slip|noslip|full)"
  exit 1
fi

case "$MISSION" in
  straight|turn|curve|slip_test|all) ;;
  *) echo "Unknown mission: $MISSION"; exit 1 ;;
esac
ENABLE_SLIP="true"
if [[ "$MODE" == "noslip" ]]; then
  ENABLE_SLIP="false"
fi

PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$PROJECT_ROOT"

echo "============================================================"
echo "  rover_project"
echo "  MODE=$MODE   MISSION=$MISSION   enable_slip=$ENABLE_SLIP"
echo "============================================================"

# Один и тот же сценарий для WSL и запуска внутри контейнера.
if [[ ! -f /.dockerenv ]]; then
  docker compose -f docker/docker-compose.yml up -d --build
  exec docker compose -f docker/docker-compose.yml exec -T rover \
    bash run.sh --mode "$MODE" --mission "$MISSION"
fi
set +u
source /opt/ros/humble/setup.bash
set -u
mkdir -p results
if [[ ! -f missions/straight.csv || ! -f missions/turn.csv ||
      ! -f missions/curve.csv || ! -f missions/slip_test.csv ]]; then
  python3 scripts/make_missions.py
fi
xacro models/rover.urdf.xacro enable_slip:="$ENABLE_SLIP" rear_suspension:=false -o "results/rover_$MODE.urdf"
python3 scripts/calc_refs.py --mode "$MODE" --mission "$MISSION"

# --- 5. симуляция ---
MISSIONS_TO_RUN=()
if [[ "$MISSION" == "all" ]]; then
  MISSIONS_TO_RUN=("straight" "turn" "curve")
  if [[ "$MODE" != "noslip" ]]; then
    MISSIONS_TO_RUN+=("slip_test")
  fi
else
  MISSIONS_TO_RUN=("$MISSION")
fi

for m in "${MISSIONS_TO_RUN[@]}"; do
  echo "[run.sh] ------------- миссия $m ($MODE) -------------"
  rm -f "results/gazebo_$m.csv" "results/gazebo_cmd_$m.csv"
  timeout 180s ros2 launch launch/sim.launch.py \
    mission:="$m" mode:="$MODE" rviz:=false gui:=false
  test -s "results/gazebo_$m.csv"
  test -s "results/gazebo_cmd_$m.csv"
  if [[ "$m" == straight ]]; then
    python3 scripts/compare.py --gate
  fi
done

python3 scripts/compare.py --mode "$MODE" --mission "$MISSION"
python3 scripts/stability.py --mode "$MODE"
mkdir -p "results/$MODE"
for m in "${MISSIONS_TO_RUN[@]}"; do
  cp results/{ref,gazebo,gazebo_cmd,live_errors}_"$m".csv "results/$MODE/"
done
cp results/{validation,trajectory_metrics}.csv "results/$MODE/"
