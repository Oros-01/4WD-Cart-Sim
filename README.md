# rover_project — динамическая модель тележки в Gazebo Classic 11 + ROS 2 Humble

Четырёхколёсная тележка (задний привод, переднее руление, пассивная подвеска
передних колёс) с переключаемой физикой: **неголономная (`noslip`)** и
**с проскальзыванием шин (`slip`)**. Единый репозиторий, единая точка входа
`run.sh`, единый источник чисел `config/params.yaml`.

---

## 1. Быстрый старт

Требования: Windows + WSL 2 (Ubuntu 22.04) + Docker Desktop с WSL-интеграцией,
WSLg для GUI.

```bash
# 1) один раз: собрать образ и поднять контейнер
docker compose -f docker/docker-compose.yml up -d --build

# 2) прогнать всё в slip-режиме
MODE=slip ./run.sh

# 3) прогнать всё в noslip-режиме
MODE=noslip ./run.sh

# 4) одна конкретная миссия
MODE=slip MISSION=turn ./run.sh
```

Всё воспроизводится одной командой: URDF пересобирается под `MODE`, эталоны
пересчитываются, миссии прогоняются, строятся CSV и графики.

Если GUI не нужен (CI, headless):

```bash
MODE=slip MISSION=straight ./run.sh   # в run.sh уже gui:=false rviz:=false
```

Для интерактивного запуска с RViz и Gazebo GUI:

```bash
docker compose exec rover bash -lc "
  source /opt/ros/humble/setup.bash &&
  ros2 launch launch/sim.launch.py mission:=turn mode:=slip rviz:=true gui:=true
"
```

---

## 2. Режимы

| Режим | Математика | Gazebo | Когда использовать |
|---|---|---|---|
| `noslip` | Неголономная редукция: `v_y=0`, состояние `(x,y,psi,v)` | ODE friction, без `WheelSlip` | Базовый эталон, «идеальный контакт» |
| `slip` | Полная модель: `vx, vy, psi_dot, omega_RL, omega_RR`, `kappa`, `alpha`, clip по `mu*N` | ODE friction + `libgazebo_ros_wheel_slip.so` (4 экземпляра) | Модель с проскальзыванием, снос/занос |
| `full` | `slip` (без крена; расширение — по желанию) | как `slip` | Расширенный анализ |

Переключение — одна переменная `MODE`. `run.sh` пересобирает URDF через
`xacro enable_slip:=true|false`, пересчитывает эталоны под режим.

---

## 3. Структура

```
rover_project/
├── run.sh
├── config/
│   ├── params.yaml
│   └── conventions.md
├── docker/
│   ├── Dockerfile
│   └── docker-compose.yml
├── models/
│   ├── rover.urdf.xacro
│   └── flat.world
├── rviz/
│   └── rover.rviz
├── launch/
│   └── sim.launch.py
├── scripts/
│   ├── make_missions.py
│   ├── calc_refs.py
│   ├── sim_runner.py
│   ├── compare.py
│   ├── stability.py
│   └── sweep.py
├── missions/            # генерируется make_missions.py
└── results/             # создаётся при запуске
```

---

## 4. Ожидаемые числа валидации

`results/validation.csv` (5 скалярных проверок):

| Проверка | Ожидание | Откуда |
|---|---|---|
| `v_ss` (straight, `tau=5`) | ≈ 11.44 м/с | `m_eff·dv/dt = 2τ/r − f_roll·m·g`, `m_eff = 58 + 2·0.02/0.15²` |
| `R_ss` (turn, `delta=0.25`) | ≈ 3.916 м | `L / tan(0.25)` |
| `psi_dot_amp` (curve) | ≈ 0.667 рад/с | `v·tan(delta)/L` при `delta_max_curve = 0.2` |
| `x0` (подвеска) | 0.0095 м | `m_total·g/4 / k = 58·9.81/4 / 15000` |
| `a_roll` | 0.0981 м/с² | `f_roll·g = 0.01·9.81` |

`results/trajectory_metrics.csv` — RMSE и max_abs по `v_x`, `psi_dot`, `e_xy`
для каждой миссии. `results/stability_map.csv/.png` — карта `(v, delta)` с
максимальной вещественной частью собственных значений.

---

## 5. Живое сравнение

`sim_runner.py` при каждом прогоне:
- публикует `/cmd_vel` из `missions/<m>.csv` (пересчёт `tau → v_ref`),
- подписан на `/odom` и `/joint_states`,
- каждые 0.5 с печатает в лог:
  `t | e_xy | e_psi | v_ref | v_act | kappa_RL | alpha_RL`,
- пишет `results/gazebo_<m>.csv` и `results/live_errors_<m>.csv`,
- публикует в RViz `/ref_path` (красный) и `/actual_path` (зелёный).

---

## 6. Важное замечание про ground truth в `slip`

`libgazebo_ros_ackermann_drive.so` публикует `/odom` по колёсным энкодерам
(dead reckoning). В `noslip` это совпадает с истиной; в `slip` колёса крутятся
быстрее, чем едет кузов, — `/odom` «убегает» от эталона. Это ровно то, что
показывает разницу моделей.

Для количественной валидации `slip`-физики Gazebo против `calc_refs` добавьте
в `rover.urdf.xacro` плагин `libgazebo_ros_p3d.so` (см. примечание в Части 2)
и подпишитесь на `/ground_truth` в `sim_runner.py`. В текущей поставке это
оставлено опцией, чтобы не усложнять baseline.

---

## 7. Ограничения

- Модель `slip` — плоская (без крена и перераспределения `N_i`). Крен и
  вертикальные перемещения — задел под `full`, в текущей поставке не реализованы.
- Подвеска — только на передних колёсах (`implicitSpringDamper`), `springReference`
  подобран под статическую просадку `x0 = 0.0095`.
- `sweep.py` по умолчанию считает только эталоны (без Gazebo) — 81 комбинация
  × Gazebo заняла бы часы. Флаг `--with-gazebo` оставлен как задел.
- `stability.py` для `slip` использует приближённое равновесие
  (`vy=0`, `omega=v/r`), что адекватно при малых `delta` и малых `kappa`.

---

## 8. Что делать, если что-то не запускается

| Симптом | Причина | Решение |
|---|---|---|
| RViz не открывается | нет WSLg / не проброшен `DISPLAY` | проверить `echo $DISPLAY` в контейнере; `LIBGL_ALWAYS_SOFTWARE=1` |
| Gazebo падает | нет `libgl1-mesa-glx` | пересобрать образ (`docker compose build --no-cache`) |
| `xacro` не найден | не sourced `/opt/ros/humble/setup.bash` | в `run.sh` используется `bash -lc`, bashrc источник ROS |
| URDF не найден в launch | не выполнен шаг 3 `run.sh` | запускать всё через `run.sh`, а не `ros2 launch` вручную |
| `spawn_entity` падает | модель проваливается | проверить `z=0.45` в `sim.launch.py` и `springReference` |
| `trajectory_metrics.csv` пуст | `gazebo_*.csv` не создан | `sim_runner.py` завершился раньше, чем накопил данные; смотреть `timeout 180s` в `run.sh` |
```
