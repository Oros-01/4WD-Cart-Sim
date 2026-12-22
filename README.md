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
docker compose -f docker/docker-compose.yml exec rover bash -lc "
  source /opt/ros/humble/setup.bash &&
  ros2 launch launch/sim.launch.py mission:=turn mode:=slip rviz:=true gui:=true
"
```

---

## 2. Режимы

| Режим | Математика | Gazebo | Когда использовать |
|---|---|---|---|
| `noslip` | Неголономная редукция: `v_y=0`, состояние `(x,y,psi,v)` | ODE friction, без `WheelSlip` | Базовый эталон, «идеальный контакт» |
| `slip` | Полная модель: `vx, vy, psi_dot, omega_RL, omega_RR`, `kappa`, `alpha`, clip по `mu*N` | ODE friction + `libWheelSlipPlugin.so` (4 экземпляра) | Модель с проскальзыванием, снос/занос |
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
- публикует через `cmd_publisher.py` команды `/cmd_vel` из `missions/<m>.csv` (пересчёт `tau → v_ref`),
- подписан на `/odom` и `/joint_states`,
- каждые 0.5 с печатает в лог:
  `t | e_xy | e_psi | v_ref | v_act | kappa_RL | alpha_RL`,
- пишет `results/gazebo_<m>.csv` и `results/live_errors_<m>.csv`,
- публикует в RViz `/ref_path` (красный) и `/actual_path` (зелёный).

---

## 6. Измерения и расчёт

В ROS 2 Humble плагин Ackermann использует положение модели в мире для /odom.
В angular.z передаётся угол руля в радианах. Регулятор скорости прикладывает одинаковое усилие к задним шарнирам.
В gazebo_cmd_*.csv записаны входной момент на колесо, угол и опубликованная целевая скорость.
Фактический момент двигателя этими колонками не измеряется.
Координаты x, y приведены к середине задней оси. [Исходный код плагина](https://github.com/ros-simulation/gazebo_ros_pkgs/blob/ros2/gazebo_plugins/src/gazebo_ros_ackermann_drive.cpp).

В PowerShell из корня проекта можно выполнить:

```powershell
docker compose -f docker/docker-compose.yml up -d --build
docker compose -f docker/docker-compose.yml exec -T rover bash run.sh --mode noslip
docker compose -f docker/docker-compose.yml exec -T rover bash run.sh --mode slip
```

Запускайте режимы последовательно. Журналы каждого завершённого прогона копируются в results/<mode>/.
Для сводного отчёта выполните оба полных прогона, последним slip.
В контейнере из /ws выполните `python3 scripts/sweep.py` и `python3 scripts/report.py`.
Для локального расчёта установите numpy, scipy, sympy, pandas, matplotlib, PyYAML и Jupyter.
В корне проекта выполните `python scripts/make_missions.py`, затем откройте calc.ipynb и выполните все ячейки.
Экспорт HTML выполняется командой `jupyter nbconvert --to html calc.ipynb`.

В validation.csv expected содержит ориентиры README, ref — текущий расчёт.
Ошибка в процентах считается относительно ref. При расхождении скорости свыше 20% серия останавливается.
На прямой сравниваются средние скорости на 12–15 с. Постоянная тяга продолжает разгонять тележку.
Для измерения a_roll требуется свободный выбег с отключённым приводом.

## 7. Ограничения

- Модель `slip` — плоская (без крена и перераспределения `N_i`). Крен и
  вертикальные перемещения — задел под `full`, в текущей поставке не реализованы.
- Подвеска — только на передних колёсах (`implicitSpringDamper`), `springReference`
  подобран под статическую просадку `x0 = 0.0095`.
- `sweep.py` по умолчанию считает только эталоны (без Gazebo) — 81 комбинация
  × Gazebo заняла бы часы. Влияние h, k, c оценено отдельно от плоских уравнений.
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
`

## Файлы сдачи

- calc.ipynb и calc.html содержат вывод уравнений, проверку предельных случаев и численное решение. Повторный запуск ноутбука пишет эталоны в results/notebook/.
- report.pdf содержит условия эксперимента, графики и сравнение ошибок.
- results/noslip/ и results/slip/ содержат отдельные журналы, команды, эталоны, таблицы валидации и метрики.
- config/conventions.md связывает параметры с элементами URDF.
- В full используется та же плоская модель, что и в slip.

## Демонстрация четырёх подвесок на неровностях

Xacro по умолчанию строит подвеску на всех четырёх колёсах. Шарниры
susp_FL, susp_FR, susp_RL, susp_RR работают независимо, передние колёса
также рулятся, задние приводятся в движение. Ступица и выступающий
индикатор вращаются вместе с каждым колесом.

run.sh использует rear_suspension:=false для воспроизводимости прежней
валидации плоской модели. Для демонстрации новой конструкции выполните
в контейнере из /ws:

```bash
source /opt/ros/humble/setup.bash
xacro models/rover.urdf.xacro enable_slip:=true rear_suspension:=true -o results/rover_bumps.urdf
ros2 launch gazebo_ros gazebo.launch.py world:=/ws/models/bumps.world gui:=true
```

Во втором терминале того же контейнера:

```bash
source /opt/ros/humble/setup.bash
ros2 run gazebo_ros spawn_entity.py -entity rover -file /ws/results/rover_bumps.urdf -z 0.32
python3 scripts/demo_bumps.py
```

Тележка автоматически движется туда и обратно через шесть препятствий
высотой до 45 мм. Скрипт сообщает положение кузова и ход всех четырёх
подвесок в миллиметрах. Ctrl+C завершает управление.
Траектория по неровностям является отдельной качественной демонстрацией.
Для неё требуется отдельная динамическая модель с креном и тангажом,
чтобы проводить количественную валидацию.

## Ручное управление

После загрузки тележки в Gazebo завершите demo_bumps.py и в том же
контейнере запустите `python3 scripts/manual_control.py` с подключённым
графическим дисплеем. Откроется панель управления.

W/↑ — вперёд, S/↓ — назад, A/← — влево, D/→ — вправо.
Одновременно удерживайте клавиши движения и поворота. Пробел
останавливает тележку. При отпускании клавиш и потере фокуса панель
отправляет команду остановки. Скорость регулируется ползунком;
доступны также экранные кнопки, включая поворот с движением.

## Камера и расчёт четырёх подвесок

Для слежения запустите сервер сцены bumps.world с gui:=false, загрузите
rover_bumps.urdf под именем rover, затем в отдельных терминалах контейнера
из /ws выполните команды ниже. Для клиента нужны WSLg, DISPLAY=:0 и
смонтированный сокет /tmp/.X11-unix. Используйте один экземпляр gzclient.

```bash
bash scripts/view.sh
```

```bash
source /opt/ros/humble/setup.bash
python3 scripts/manual_control.py
```

В списке пульта выберите общий вид, передние или задние стойки либо
свободную камеру. Первые три ракурса следуют за положением и курсом кузова.
Полосы показывают ход шарниров в пределах ±50 мм. Витки в URDF закреплены
на нижних опорах, их шаг постоянен. Сжатие видно по перемещению штока
относительно корпуса и показаниям датчиков.

Для измерений на чистой сцене запустите только сервер и модель в начале
координат. В контейнере с правом записи в /ws после подключения ROS выполните
`python3 scripts/measure_bumps.py` без пульта и автоматической демонстрации.
После прохода выполните `python3 scripts/mechanics_report.py` из корня проекта.
Скрипт строит mechanics.pdf для штатного набора параметров, таблицы
results/suspension.csv и results/suspension_metrics.csv. В отчёте приведены
числа для данной конфигурации. При изменении параметров пересчитайте
также текстовые примеры. Анализ использует измеренную траекторию как вход.
Исторический report.pdf описывает плоские заезды с жёсткой задней осью.
