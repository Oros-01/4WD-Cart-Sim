## Параметр → тег URDF/плагина

| Параметр в params.yaml | Куда в URDF | Пример значения |
|---|---|---|
| `mass.m_chassis` | `base_link/inertial/mass` | `<mass value="50.0"/>` |
| `inertia.Ixx_chassis` | `base_link/inertial/inertia/@ixx` | `ixx="2.0"` |
| `inertia.Iyy_chassis` | `base_link/inertial/inertia/@iyy` | `iyy="5.0"` |
| `inertia.Izz_chassis` | `base_link/inertial/inertia/@izz` | `izz="6.0"` |
| `geometry.h_cg` | `base_link/inertial/origin/@xyz` (z) | `<origin xyz="0 0 0.3"/>` |
| `mass.m_wheel` | `wheel_*/inertial/mass` | `<mass value="2.0"/>` |
| `inertia.I_wheel` | `wheel_*/inertial/inertia/@iyy` (ось качения — y) | `iyy="0.02"` |
| — (геометрия колеса) | `wheel_*/inertial/inertia/@ixx,@izz` | `ixx=izz=0.01` (≈ ½ от iyy) |
| `geometry.r` | `wheel_*/visual/geometry/cylinder/@radius` | `radius="0.15"` |
| — (ширина колеса) | `cylinder/@length` | `length="0.05"` |
| `geometry.L` | смещение осей по x от `base_link` | задняя ось: x = −L/2, передняя: x = +L/2 |
| `geometry.B` | смещение колёс по y от `base_link` | левое: y = +B/2, правое: y = −B/2 |
| `geometry.l_f`, `l_r` | `base_link/inertial/origin/@xyz` (x) | `x = l_f − L/2` (если ЦМ смещён) |
| `suspension.k` | `<gazebo reference="susp_FL"><springStiffness>` | `15000` |
| `suspension.c` | `<gazebo reference="susp_FL"><damping>` | `150` |
| `suspension.x0` | справочно; **в URDF не ставить** | — |
| `springReference` | `<gazebo reference="susp_FL"><springReference>` | подбирается Track 2 по статике |
| `tire.mu1` | `<surface><friction><ode><mu>` | `1.8` |
| `tire.mu2` | `<surface><friction><ode><mu2>` | `1.6` |
| `tire.f_r` | `<surface><friction><ode><rolling_friction>` | `0.01` |
| `steering.delta_max` | `AckermannSteering/<steering_limit>` | `0.52` |
| `steering.steer_p_gain` | `AckermannSteering/<steer_p_gain>` | `0.5` |
| `geometry.L` | `AckermannSteering/<wheel_base>` | `1.0` |
| `geometry.B` | `AckermannSteering/<wheel_separation>` | `0.6` |
| — (имена шарниров) | `AckermannSteering/<left_steering_joint>`, `<right_steering_joint>` | `steer_FL`, `steer_FR` |
| — (имена колёс) | `AckermannSteering/<left_front_wheel_joint>`, `<right_front_wheel_joint>` | `wheel_FL`, `wheel_FR` |