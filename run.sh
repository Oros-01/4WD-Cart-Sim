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

# --- 1. контейнер ---
docker compose -f docker/docker-compose.yml up -d --build
echo "[run.sh] контейнер rover_sim поднят"

# --- 2. миссии ---
if [[ ! -f missions/straight.csv || ! -f missions/turn.csv || \
      ! -f missions/curve.csv   || ! -f missions/slip_test.csv ]]; then
  echo "[run.sh] генерация миссий..."
  docker compose -f docker/docker-compose.yml exec -T rover \
    python3 scripts/make_missions.py
fi

# --- 3. URDF под режим ---
echo "[run.sh] сборка URDF (xacro enable_slip:=$ENABLE_SLIP)..."
docker compose -f docker/docker-compose.yml exec -T rover bash -lc "
  mkdir -p results && \
  xacro models/rover.urdf.xacro enable_slip:=${ENABLE_SLIP} \
    > results/rover_${MODE}.urdf && \
  echo '[xacro] OK: results/rover_${MODE}.urdf'
"

# --- 4. эталоны ---
echo "[run.sh] расчёт эталонов (calc_refs.py)..."
docker compose -f docker/docker-compose.yml exec -T rover \
  python3 scripts/calc_refs.py --mode "$MODE"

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
  # ROS 2 launch завершится, когда sim_runner завершит работу и выйдет.
  docker compose -f docker/docker-compose.yml exec -T rover \
    bash -lc "
      source /opt/ros/humble/setup.bash && \
      timeout 180s ros2 launch launch/sim.launch.py \
        mission:=${m} mode:=${MODE} rviz:=false gui:=false \
      || echo '[launch] завершён с кодом '\$?
    "
done

# --- 6. пост-обработка ---
echo "[run.sh] compare.py..."
docker compose -f docker/docker-compose.yml exec -T rover \
  python3 scripts/compare.py --mode "$MODE"

# --- 7. устойчивость ---
echo "[run.sh] stability.py..."
docker compose -f docker/docker-compose.yml exec -T rover \
  python3 scripts/stability.py --mode "$MODE"

echo "============================================================"
echo "  Готово. Смотри results/:"
echo "    validation.csv, trajectory_metrics.csv, compare_*.png,"
echo "    stability_map.csv/.png"
echo "============================================================"