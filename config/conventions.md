# Соглашения проекта

## Оси мира
- **x** — вперёд, **y** — влево, **z** — вверх.

## Знаки шарниров
- `drive_RL/RR` — continuous, ось **y**, `+tau` → движение вперёд.
- `steer_FL/FR` — revolute, ось **z**, `+delta` → поворот влево.
- `susp_FL/FR` — prismatic, ось **z**, `+x` → колесо вверх относительно кузова (сжатие подвески).

## Имена
- Колёса: `wheel_RL`, `wheel_RR`, `wheel_FL`, `wheel_FR`.
- Шарниры: `drive_RL`, `drive_RR`, `steer_FL`, `steer_FR`,
  `wheel_FL_joint`, `wheel_FR_joint`, `susp_FL`, `susp_FR`.
- Промежуточные звенья: `susp_link_FL/FR`, `steer_link_FL/FR`.

## Форматы CSV
- `missions/*.csv`: `t, tau, delta` — время [с], момент на заднее колесо [Н·м], угол руления [рад].
- `results/ref_<m>.csv`:
  `t, v_x, v_y, x, y, psi, psi_dot, omega_RL, omega_RR, kappa_RL, kappa_RR, alpha_RL, alpha_RR, delta`.
- `results/gazebo_<m>.csv`:
  `t, v_x, x, y, psi, psi_dot, steer_FL, steer_FR, susp_FL, susp_FR, omega_RL, omega_RR`.
- `results/live_errors_<m>.csv`:
  `t, e_xy, e_psi, v_ref, v_act, kappa_RL, alpha_RL`.

## Модель проскальзывания (slip)
- `kappa_i = (r*omega_i - v_long_i) / max(|r*omega_i|, |v_long_i|, eps)`
- `alpha_i = atan2(v_lat_i, max(|v_long_i|, eps))`
- `F_x_i = clip(C_kappa * kappa_i, -mu_long*N, mu_long*N)`
- `F_y_i = -clip(C_alpha * alpha_i, -mu_lat*N, mu_lat*N)`
- Знак `alpha`: положительный, если колесо скользит влево; `F_y` направлена вправо (против скольжения).

## Момент относительно CG
- `M_z = r_x * F_y_body - r_y * F_x_body`, где `(r_x, r_y)` — точка контакта в body-frame.
- Задняя ось: `r_x = -l_r`, передняя: `r_x = +l_f`; левая сторона: `r_y = +B/2`, правая: `r_y = -B/2`.