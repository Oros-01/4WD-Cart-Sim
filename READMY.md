# README — Динамическая модель четырёхколёсной тележки в Gazebo

## О проекте и статусе

Проект посвящён разработке и исследованию динамической модели четырёхколёсной тележки с задним приводом, передним рулевым управлением и пассивной подвеской «пружина + демпфер» в среде Gazebo, с проверкой расчётной модели на простых миссиях.

**Текущий статус (Track 0 — расчётная часть): ГОТОВО и проверено.**
Символьный вывод уравнений движения (SymPy), численное интегрирование по трём миссиям и первичная таблица валидации выполнены. Результаты лежат в репозитории; колонки Gazebo в таблицах заполняются автоматически после появления логов симуляции.

---

## Структура репозитория

```text
Termeh/
├── params.yaml                  # ЕДИНЫЙ источник всех чисел (СИ)
├── conventions.md               # Соглашения: оси, знаки, имена шарниров, формат CSV
├── calc.ipynb                   # Расчётная часть: SymPy-вывод + численное интегрирование
├── calc.html                    # Экспорт ноутбука для отчёта
├── rover.urdf                   # Модель Gazebo Classic (Track 1 + Track 2)
├── flat.world                   # Мир: плоскость, трение, физика ODE (Track 1)
├── cmd_publisher.py             # Публикатор команд из CSV по таймеру (Track 2)
├── docs/
│   └── urdf_map.md              # Таблица «параметр params.yaml → тег URDF/плагина»
├── missions/
│   ├── straight.csv             # Миссия 1: прямая (t, tau, delta)
│   ├── turn.csv                 # Миссия 2: поворот
│   └── curve.csv                # Миссия 3: кривая (синусоидальное руление)
├── scripts/
│   └── make_missions.py         # Генератор CSV-миссий
└── results/
    ├── ref_straight.csv         # Эталон расчёта: прямая
    ├── ref_turn.csv             # Эталон расчёта: поворот
    ├── ref_curve.csv            # Эталон расчёта: кривая
    ├── ref_straight.png         # Графики эталонов
    ├── ref_turn.png
    ├── ref_curve.png
    ├── ref_curve_ctrl.png
    ├── validation.csv           # Таблица валидации (колонка «Расчёт» заполнена)
    └── trajectory_metrics.csv   # Поточечная сверка (появится после логов Gazebo)
```

> **Важно:** `results/ref_*.csv` — это результат **расчёта**, а не Gazebo. Для их получения Gazebo не нужен.

---

## Единый источник чисел и соглашения

Все параметры (геометрия, массы, инерции, подвеска, шины, руление) заданы в **`params.yaml`**. Никакие числа в URDF, плагинах или расчётном коде не должны задаваться «на глаз» — только из `params.yaml`.

Ключевые параметры:
- Геометрия: `L = 1.0 м`, `B = 0.6 м`, `r = 0.15 м`, `h_cg = 0.30 м`
- Массы: `m_chassis = 50 кг`, `m_wheel = 2 кг` (итого `m_total = 58 кг`)
- Подвеска: `k = 15000 Н/м`, `c = 150 Н·с/м`, статическая деформация `x0 = 0.0095 м`
- Шины: `mu1 = 1.8`, `mu2 = 1.6`, `f_r = 0.01`
- Руление: `delta_max = 0.52 рад` (~30°)

**Соглашения по осям и знакам** (подробно в `conventions.md`):
- Мир: `x` — вперёд, `y` — влево, `z` — вверх.
- Задние колёса: `continuous`, ось `y`, положительный момент → движение вперёд.
- Передние колёса: подвеска `prismatic` (ось `z`) + руление `revolute` (ось `z`); положительный `delta` → поворот **влево**.
- Имена шарниров: `drive_RL`, `drive_RR`, `susp_FL`, `susp_FR`, `steer_FL`, `steer_FR`.
- Формат CSV миссий: `t,tau,delta` (`t` — с, `tau` — Н·м на одно заднее колесо, `delta` — рад).

---

## Как запустить расчётную часть (`calc.ipynb`)

### Вариант 1 — Google Colab (рекомендуется, если нет локального Python)

1. Соберите `Termeh.zip` из папки проекта (обязательно внутри должны быть `calc.ipynb`, `params.yaml`, `missions/*.csv`; папку `results/` можно не загружать или создать пустой — её создаст ноутбук).
2. Откройте Colab → **New notebook** или загрузите `calc.ipynb` через *File → Upload notebook*.
3. В самой первой ячейке выполните распаковку и переход в папку проекта:

```python
from google.colab import files
import zipfile, os

uploaded = files.upload()  # выберите Termeh.zip
zip_name = next(iter(uploaded))
with zipfile.ZipFile(zip_name, "r") as z:
    z.extractall("/content")

os.chdir("/content/Termeh" if os.path.isdir("/content/Termeh") else "/content")
os.makedirs("results", exist_ok=True)
os.makedirs("missions", exist_ok=True)
print("cwd:", os.getcwd(), "| files:", os.listdir("."))
```

4. Выполните **Runtime → Run all**. Блоки 0–7 посчитают эталоны, блок 8 создаст `results/validation.csv`, блок 8.1 напечатает, что Gazebo-логов ещё нет (это нормально).
5. Чтобы скачать результаты в «Загрузки» по одному файлу:

```python
import os, time
from google.colab import files

os.chdir("/content/Termeh" if os.path.isdir("/content/Termeh") else "/content")
os.system("jupyter nbconvert --to html calc.ipynb")

for f in [
    "calc.ipynb", "calc.html", "params.yaml", "conventions.md",
    "missions/straight.csv", "missions/turn.csv", "missions/curve.csv",
    "results/ref_straight.csv", "results/ref_turn.csv", "results/ref_curve.csv",
    "results/validation.csv",
    "results/ref_straight.png", "results/ref_turn.png",
    "results/ref_curve.png", "results/ref_curve_ctrl.png"
]:
    if os.path.exists(f):
        files.download(f)
        time.sleep(1.5)
```

Если браузер блокирует очередь скачиваний — разрешите всплывающие окна/автозагрузки для Colab или скачайте файлы через панель папок слева (правой кнопкой → Download).

### Вариант 2 — локально (Jupyter)

Из корня проекта:

```bash
pip install sympy numpy scipy pandas pyyaml matplotlib
jupyter notebook calc.ipynb
```

Выполнить все ячейки сверху вниз (`Restart & Run All`). Ноутбук создаст `results/`, сохранит `ref_*.csv`, графики и `validation.csv`.

---

## Что получается в расчёте (ожидаемые значения)

После успешного прогона в `results/validation.csv` должны быть заполнены колонки «Расчёт»:

| Проверка | Расчёт | Допуск |
|---|---|---|
| Прямая: установившаяся скорость \(v_{ss}\), м/с | ≈ **11.44** | 10% |
| Поворот: установившийся радиус \(R_{ss}\), м | ≈ **3.916** | 15% |
| Кривая: амплитуда \(\dot\psi\), рад/с | ≈ **0.667** | 20% |
| Подвеска: статическая просадка \(x_0\), м | **0.0095** | 20% |
| Прямая: замедление качения \(f_r g\), м/с² | **0.0981** | 20% |

**Про миссии:**
- `straight.csv`: ступенька тяги `tau = 5.0 Н·м` с \(t=1\) с, `delta = 0`.
- `turn.csv`: `tau = 2.0 Н·м`, `delta = 0.25 рад` с \(t=6\) с, радиус \(R = L/\tan\delta \approx 3.92\) м.
- `curve.csv`: `tau = 2.0 Н·м`, `delta` — один период синуса амплитудой `0.2 рад` на \(t \in [3,13]\) с.
- **Почему `tau = 2.0` в turn/curve:** при `tau = 5.0` и радиусе 3.9 м боковое ускорение \(v^2/R\) превышает \(\mu_2 g\), и в Gazebo колёса уйдут в снос. При `tau = 2.0` боковое ускорение \(\approx 0.4\text{–}0.6g < 1.6g\).

---

## Что делать остальным участникам (Handoff)
Ниже — расширенная версия раздела **«Оставшиеся задачи для участников»**, которую можно вставить в `README.md`. Она написана так, чтобы человек, впервые открывший репозиторий, понял общую логику проекта, свою роль, с какими файлами работать и как проверить результат.

---

# Как устроен проект и кто что делает

## Общая логика (прочитай первым)

Проект состоит из двух независимых моделей одной и той же тележки, которые затем сравниваются:

1. **Расчётная модель (Python / SymPy)** — `calc.ipynb`.  
   Здесь из `params.yaml` и `missions/*.csv` получаются эталонные траектории `results/ref_*.csv`. Эта часть **уже готова** (Track 0).
2. **Симуляционная модель (Gazebo)** — `rover.urdf`, `flat.world`, `cmd_publisher.py`.  
   Здесь та же тележка едет по тем же самым миссиям `missions/*.csv`, но по законам физики Gazebo. Логи складываются в `results/gazebo_*.csv` (Track 1, 2, 3).
3. **Сверка** — снова в `calc.ipynb` (блоки 8 и 8.1).  
   Ноутбук сам сравнивает `ref_*.csv` и `gazebo_*.csv`, заполняет `results/validation.csv` и `results/trajectory_metrics.csv`. На основе этого Track 4 собирает отчёт.

**Главное правило:** числа не придумываются в URDF и не правятся в коде «на глаз». Единственный источник параметров — `params.yaml`. Оси, знаки и имена шарниров — только по `conventions.md`.

### Что уже лежит в репозитории (готово, можно использовать)

- `params.yaml` — все физические параметры.
- `conventions.md` — оси мира, оси шарниров, имена колёс, формат CSV.
- `docs/urdf_map.md` — таблица «параметр из `params.yaml` → куда вставлять в URDF/плагины».
- `missions/straight.csv`, `turn.csv`, `curve.csv` — три миссии (`t, tau, delta`).
- `results/ref_straight.csv`, `ref_turn.csv`, `ref_curve.csv` — эталоны расчёта.
- `results/validation.csv` — таблица валидации, колонка «Расчёт» заполнена, «Gazebo» пока `None`.
- `calc.ipynb`, `calc.html` — расчётный ноутбук и его HTML-версия.
- Базовые `rover.urdf` и `flat.world` — каркас для Gazebo Classic (можно брать за основу и дорабатывать).

---

## Track 1 — Модель URDF и мир Gazebo

**Твоя зона:** `rover.urdf`, `flat.world`.  
**Цель:** физически корректная тележка (геометрия, массы, инерции, шарниры) и плоскость с нужным трением, которая стабильно стоит в Gazebo Classic.

### Что уже сделано за тебя
- Даны `params.yaml` (все числа), `conventions.md` (какие оси и имена), `docs/urdf_map.md` (что куда переносить), а также базовые `rover.urdf` и `flat.world`.

### Что нужно сделать
1. **Проверить `rover.urdf` по `params.yaml`:**
   - `base_link`: `mass=50`, `ixx=2, iyy=5, izz=6`, `origin` в центре масс (ось колёс на `z=-0.30` от `base_link`).
   - Задние колёса `wheel_RL`, `wheel_RR`: `mass=2.0`, `I_wheel (iyy)=0.02`, `ixx=izz=0.01`, радиус `0.15`.
   - Передние колёса `wheel_FL`, `wheel_FR`: цепочка `base_link` → `susp_*` (prismatic, ось `z`) → `steer_*` (revolute, ось `z`) → `wheel_*_joint` (continuous, ось `y`).
   - Ширина колеса (в `cylinder length`) — произвольная разумная (например, `0.08`), в `params.yaml` её нет.
   - Проверить, что суммарная масса = `50 + 4*2.0 = 58 кг` (в передних колёсах масса распределена между `susp_link`, `steer_link` и `wheel_FL/FR` в сумме 2.0 кг).
2. **Проверить `flat.world`:**
   - Плоскость `200×200`, трение `mu=1.8`, `mu2=1.6`, `rolling_friction=0.01`.
   - Шаг физики `max_step_size = 0.001` (важно для устойчивости подвески `k=15000`).
3. **Запустить и убедиться, что модель стабильна:**
   ```bash
   ros2 launch gazebo_ros gazebo.launch.py world:=flat.world
   ros2 run gazebo_ros spawn_entity.py -entity rover -file rover.urdf -z 0.45
   ```
   (Высота `0.45` м — чтобы колёса радиуса `0.15` касались земли при расстоянии от `base_link` до оси колёс `0.30` м. Если подвеска просядет на `0.0095` м, это нормально.)
4. **Критерий готовности:**
   - Машина стоит на плоскости, не проваливается, не дрожит.
   - Колёса касаются земли.
   - В `ros2 topic list` есть `/joint_states` (плагин уже в URDF) с шарнирами `susp_FL`, `susp_FR`, `steer_FL`, `steer_FR`, `drive_RL`, `drive_RR`.
   - Статическое положение `susp_FL`/`susp_FR` около `+0.0095` м (или `-0.0095`, если ось/знак отличаются — тогда зафиксировать это в отчёте и передать Track 2).

### Частые проблемы
- **Машина проваливается или подпрыгивает:** неправильная высота спавна (`-z`) или `implicitSpringDamper` не включён.
- **Колёса не крутятся/не рулят:** перепутаны имена joint или оси.
- **Конфликты с Track 2:** Track 1 пишет только `<link>`, `<joint>`, `<inertial>`, `<visual>`, `<collision>`; блоки `<gazebo>` с плагинами — зона Track 2 (но базовые уже лежат в конце URDF, их можно не трогать).

---

## Track 2 — Плагины Gazebo, подвеска, публикатор команд

**Твоя зона:** блоки `<gazebo>` в `rover.urdf` (настройка плагинов, трения, подвески), файл `cmd_publisher.py`.  
**Цель:** оживить модель — чтобы она ехала по `missions/*.csv`, рулила по `delta`, держала подвеску и публиковала фактические команды.

### Что уже есть
- В `rover.urdf` подключены плагины Gazebo Classic ROS 2:
  - `libgazebo_ros_ackermann_drive.so` (руление + привод задних колёс + `/odom`);
  - `libgazebo_ros_joint_state_publisher.so` (публикует `/joint_states` для всех шарниров).
- Трение и параметры подвески (`k=15000`, `c=150`, `implicitSpringDamper=true`) уже прописаны в `<gazebo reference=...>`.

### Что нужно сделать
1. **Подобрать `springReference` по статике.**
   - Запустить Gazebo с `rover.urdf`, ничего не подавать 2–3 с.
   - Посмотреть `/joint_states`:
     ```bash
     ros2 topic echo /joint_states
     ```
   - Найти `susp_FL` / `susp_FR`. Если они ушли, например, в `0.0095` (просадка) — это нормально. Если ушли в крайние положения `±0.05` или в `0` с большой просадкой кузова, скорректировать `<springReference>` в URDF так, чтобы равновесие было около `0` при статической нагрузке (или зафиксировать полученное значение и передать Track 3 в `results/gazebo_static.json`).
2. **Проверить трение:** `mu1=1.8`, `mu2=1.6`, `rolling_friction=0.01` на всех четырёх колёсах (уже в URDF).
3. **Написать `cmd_publisher.py`:**
   - Читает CSV из `missions/` (формат `t,tau,delta`, шаг 0.1 с).
   - Публикует команды по таймеру в Gazebo.
   - **Важный момент по `tau`:** миссии задают **момент `tau` (Н·м) на одно заднее колесо**, а плагин `ackermann_drive` принимает `/cmd_vel` (`linear.x` — скорость, `angular.z` — угловая скорость рыскания). Есть два пути:
     - **Путь A (строгий момент):** не использовать `ackermann_drive` для тяги, а подавать `tau` на `drive_RL` и `drive_RR` через плагин усилия/момента (`libgazebo_ros_joint_force.so` или контроллер усилий), а `delta` — на `steer_FL`/`steer_FR` через позиционный контроллер. `/odom` брать из отдельного плагина (`libgazebo_ros_p3d.so`).
     - **Путь B (через скорость):** оставить `ackermann_drive`, а в `cmd_publisher.py` пересчитывать `tau(t)` в целевую скорость `v_ref(t)` по той же формуле, что в `calc.ipynb`:  
       \[
       m_{\text{eff}} \dot v = \frac{2\tau}{r} - f_r m_{\text{total}} g
       \]
       (интегрировать на лету или заранее), и отправлять `linear.x = v_ref`, `angular.z = v_ref * tan(delta) / L`. Так динамика совпадёт с расчётом, а `ackermann_drive` сам отработает руление и скорость.
   - Записывать **фактически поданные команды** в `results/gazebo_cmd_<mission>.csv` (`t,tau,delta` или `t,v_ref,delta`) — чтобы потом можно было убедиться, что подали ровно то, что в `missions/*.csv`.
4. **Критерий готовности:**
   - При запуске миссии `straight` машина едет прямо и разгоняется.
   - При `turn` поворачивает **влево** при `delta > 0`.
   - Подвеска не улетает в ограничители, кузов не скачет.
   - `cmd_publisher.py` не падает, логирует команды.

---

## Track 3 — Прогоны миссий в Gazebo и сбор логов

**Твоя зона:** папка `results/gazebo_*.csv`, `results/gazebo_static.json`.  
**Цель:** прогнать три миссии в Gazebo, записать те же величины, что в `ref_*.csv`, и сделать первичную сверку.

### Что уже есть
- `missions/*.csv` (что подавать), `rover.urdf` + `flat.world` (Track 1/2), `cmd_publisher.py` (Track 2), эталоны `results/ref_*.csv` (Track 0).

### Что нужно сделать
1. **Запустить мир и модель:**
   ```bash
   ros2 launch gazebo_ros gazebo.launch.py world:=flat.world
   ros2 run gazebo_ros spawn_entity.py -entity rover -file rover.urdf -z 0.45
   ```
2. **Замерить статику (2–3 с без команд):**  
   Из `/joint_states` взять установившееся положение `susp_FL` (и `susp_FR`) и сохранить в `results/gazebo_static.json`:
   ```json
   {"susp_FL_static": 0.0095}
   ```
3. **Прогнать миссии:**
   - Для каждой миссии (`straight`, `turn`, `curve`) запустить `cmd_publisher.py missions/<name>.csv`.
   - Записать `/odom` и `/joint_states` в CSV с колонками строго по `conventions.md`:
     ```csv
     t,v,x,y,psi,psi_dot,steer_FL,steer_FR,susp_FL,susp_FR
     ```
     (`v` — продольная скорость, `psi` — курс, `psi_dot` — угловая скорость; `steer_*`/`susp_*` — из `/joint_states`).
   - Сохранить как `results/gazebo_straight.csv`, `results/gazebo_turn.csv`, `results/gazebo_curve.csv`.
4. **Первая сверка (критическая точка):**
   - Сравнить среднюю скорость на последних 5 с в `gazebo_straight.csv` с `v_ss ≈ 11.44 м/с` из `results/validation.csv`.
   - Если отклонение **> 20%** — остановиться, сообщить Track 0 и Track 2, не запускать остальные миссии до выяснения (частые причины: не тот знак/масса, не подобрана `springReference`, неверный пересчёт `tau` в скорость).
   - Если всё в порядке — прогнать `turn` и `curve`, собрать логи.
5. **Передать результат:**
   - Файлы `gazebo_*.csv` и `gazebo_static.json` положить в `results/`.
   - Написать Track 0, что логи готовы — Track 0 перезапустит блоки 8 и 8.1 в `calc.ipynb`, и таблицы заполнятся.

---

## Track 4 — Координация, сборка отчёта и документации

**Твоя зона:** `README.md`, `report.pdf` / `report.html`, финальная сборка `calc.html`.  
**Цель:** превратить готовые файлы и таблицы в цельный отчёт и не дать проекту развалиться по срокам.

### Что нужно сделать
1. **Поддерживать `README.md`:** описание структуры, как запускать, кто за что отвечает, актуальные статусы.
2. **Собрать отчёт по структуре:**
   - Тема, цель, физическая постановка (из `params.yaml` и `conventions.md`).
   - Расчётная часть: краткое описание уравнений и ссылка на `calc.html`, графики `ref_*.png`.
   - Gazebo-часть: описание URDF, плагинов, подвески, трения.
   - Сверка: таблица `results/validation.csv` (5 скалярных проверок) и `results/trajectory_metrics.csv` (RMSE/max error), графики наложения (если будут сделаны).
   - Ограничения: проскальзывание (`WheelSlip`) не включено; анализ устойчивости не проводился; крен как степень свободы не введён; подвеска учтена через статическое распределение.
3. **Следить за критической точкой дня 3:** без успешной сверки `straight` в пределах 20% дальше идти нельзя — эскалировать Track 0 и Track 2.
4. **Критерий готовности:** `report.pdf`, `calc.html`, все таблицы и графики на месте, README обновлён.

---

## Быстрая шпаргалка: кто что передаёт

| Файл | Кто создаёт | Кому передаёт |
|---|---|---|
| `params.yaml`, `conventions.md`, `missions/*.csv`, `results/ref_*.csv`, `validation.csv` (Расчёт) | Track 0 | всем |
| `rover.urdf`, `flat.world` | Track 1 | Track 2 → Track 3 |
| `cmd_publisher.py`, подобранный `springReference`, `gazebo_cmd_*.csv` | Track 2 | Track 3 |
| `results/gazebo_*.csv`, `results/gazebo_static.json` | Track 3 | Track 0 (для перезапуска блоков 8/8.1) и Track 4 |
| `report.pdf`, финальный `README.md` | Track 4 | сдача |

## Как закрыть таблицу валидации после прихода Gazebo-логов

1. Положить `gazebo_straight.csv`, `gazebo_turn.csv`, `gazebo_curve.csv` (и при наличии `gazebo_static.json`) в `results/`.
2. Открыть `calc.ipynb` и перезапустить **только блок 8** и **блок 8.1**.
   - Блок 8 пересчитает `results/validation.csv` (заполнит колонки `Gazebo` и `Отклонение, %`).
   - Блок 8.1 посчитает поточечную сверку \(v(t)\) и \(\dot\psi(t)\) на сетке 0.1 с и сохранит `results/trajectory_metrics.csv`.
3. Пересобрать `calc.html` (`jupyter nbconvert --to html calc.ipynb`) и передать Track 4.

Блоки 8 и 8.1 написаны так, что **не падают при отсутствии `gazebo_*.csv`** — до прогонов Gazebo в таблице просто стоят `None`.

---

## Границы применимости (что не входит)

- Базовая модель — неголономная (без бокового проскальзывания). Плагин `WheelSlip` и модель шины с \(\kappa,\alpha\) намеренно оставлены на следующие итерации.
- Анализ устойчивости (линеаризация, собственные значения) не проводится.
- Перераспределение нормальных реакций при разгоне/повороте в базовых уравнениях учтено только на уровне статики в `params.yaml`; в расчёте используется постоянное сопротивление качению \(f_r m g\).
- Сканирование \(h_{cg}, k, c\) не проводится — взяты значения по умолчанию.
