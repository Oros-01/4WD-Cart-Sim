"""Сборка отчёта из результатов последнего полного прогона."""
from pathlib import Path
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
from compare import compute_checks, load_params

ink = "#16334a"
teal = "#00796e"
orange = "#c25720"
root = Path("results")
params = load_params()


def page(title, number):
    fig = plt.figure(figsize=(8.27, 11.69))
    fig.text(.09, .94, "4WD CART SIM    /    ДИНАМИКА ТЕЛЕЖКИ", color=teal, weight="bold")
    fig.text(.09, .885, title, size=20, color=ink, weight="bold")
    fig.text(.09, .04, "ROS 2 Humble     •     Gazebo Classic 11", color=ink, size=9)
    fig.text(.88, .04, str(number), color=teal)
    return fig


def paragraph(fig, y, title, lines):
    fig.text(.09, y, title, weight="bold", size=13, color=teal)
    fig.text(.09, y-.024, lines, va="top", size=10.4, linespacing=1.55, color=ink)


def save(pdf, fig):
    pdf.savefig(fig)
    plt.close(fig)


with PdfPages("report.pdf") as pdf:
    fig = page("Модель и условия эксперимента", 1)
    paragraph(fig, .82, "Задача", """Проверить, как четырёхколёсная тележка разгоняется и проходит поворот.
Два задних колеса получают одинаковое усилие от регулятора. Передние
колёса поворачиваются по геометрии Аккермана и имеют пружинно-
демпферную подвеску. Положительное руление соответствует левому повороту.""")
    paragraph(fig, .665, "Расчёт без проскальзывания", """База 1 м, колея 0,6 м, радиус колеса 0,15 м. Масса шасси 50 кг, колёс 8 кг.
Вращение ведущих колёс увеличивает приведённую массу до 59,78 кг.
T = mv²/2 + I(v/r)². Из уравнения Лагранжа при движении вперёд следует
(m + 2I/r²) dv/dt = 2τ/r − fmg. Скорость рыскания равна v tan(δ)/L.
При δ = 0 курс постоянен. При τ = 0 сопротивление замедляет тележку.""")
    paragraph(fig, .495, "Контакт и численное решение", """В режиме slip сила тяги зависит от относительного скольжения κ, боковая
сила — от угла увода α. По каждой оси действует ограничение μN. Нагрузки
на колёса равны mg/4. Сумма сил определяет ускорение центра масс,
сумма моментов — ускорение рыскания. Восемь переменных интегрируются
методом BDF. Для четырёх переменных noslip используется RK45.""")
    paragraph(fig, .32, "Сценарии и измерения", """straight — с 1 с задан момент 5 Н·м на колесо. turn — с 6 с угол 0,25 рад.
curve — синус руления с амплитудой 0,2 рад и периодом 10 с. В slip_test
момент достигает 20 Н·м. В Gazebo момент из CSV преобразуется в задание
скорости. Плагин регулирует привод по скорости правого заднего колеса.
Телеметрия берётся из /odom и /joint_states. Траектории приведены
к середине задней оси. Все углы заданы в радианах.""")
    save(pdf, fig)
    fig = page("Траектории и скорость", 2)
    for i, (name, title) in enumerate([("straight","Прямая"), ("turn","Поворот"),
                                       ("curve","Переменный угол"), ("slip_test","Интенсивный разгон")]):
        ax = fig.add_axes([.11+.45*(i%2), .58-.325*(i//2), .34, .225])
        for path, label, color in [(root/"noslip"/f"ref_{name}.csv","noslip",ink),
                                   (root/"slip"/f"ref_{name}.csv","slip",teal),
                                   (root/f"gazebo_{name}.csv","Gazebo",orange)]:
            if path.exists():
                d = pd.read_csv(path)
                x,y = (d.t,d.v_x) if i==0 else (d.x,d.y)
                ax.plot(x,y,label=label,color=color,lw=1.6,ls="--" if label=="noslip" else "-")
        ax.set_title(title,loc="left",color=ink,weight="bold")
        ax.set_xlabel("Время, с" if i==0 else "x, м")
        ax.set_ylabel("Скорость, м/с" if i==0 else "y, м")
        ax.grid(alpha=.22)
        ax.tick_params(labelsize=8)
        ax.legend(fontsize=8)
    paragraph(fig,.155,"Как читать графики","""На прямой сравниваются скорости, в остальных сценариях — координаты.
У slip_test есть только эталон с проскальзыванием. Линия Gazebo появляется
при наличии соответствующего журнала завершённой миссии.""")
    save(pdf,fig)
    fig = page("Проверка модели · slip",3)
    checks=compute_checks(params)
    rows=[[c["check"]]+[f"{c[k]:.4f}" if np.isfinite(c[k]) else "—"
          for k in ("expected","ref","gazebo","error_pct")] for c in checks]
    ax=fig.add_axes([.08,.61,.84,.21])
    ax.axis("off")
    table=ax.table(cellText=rows,colLabels=["Величина","README","Расчёт","Gazebo","Ошибка, %"],
                   cellLoc="center",bbox=[0,0,1,1])
    table.auto_set_font_size(False)
    table.set_fontsize(9)
    for (i,j),cell in table.get_celld().items():
        cell.set_edgecolor("white")
        cell.set_facecolor(ink if i==0 else ("#eef4f6" if i%2 else "#e1eeec"))
        cell.get_text().set_color("white" if i==0 else ink)
    paragraph(fig,.56,"Методика", """v_ss — средняя скорость на 12–15 с, м/с. При постоянном моменте разгон
продолжается. R_ss — отношение средних v и скорости рыскания с 10 с, м.
psi_dot_amp — пик модуля скорости рыскания, рад/с. x0 — просадка, м.
a_roll — модуль замедления, м/с². Прочерк означает отсутствие измерения.
Ошибка равна 100 |Gazebo − расчёт| / |расчёт|.""")
    paragraph(fig,.385,"Интерпретация", """Ориентир README 11,44 м/с зависит от окна усреднения. При тяге 5 Н·м
на колесо ускорение составляет около 1,02 м/с². За 12,5 с после начала
разгона скорость достигает 12,75 м/с. Численная модель учитывает разгон
и переходные процессы. Радиус L/tan(δ) относится к идеальному качению.""")
    paragraph(fig,.23,"Ограничения", """В плоской модели отсутствуют крен и перенос нагрузки. Карта устойчивости
показывает локальную линеаризацию около приближённых состояний.
В сканировании 81 комбинации высота, жёсткость и демпфирование влияют
на отдельные оценки подвески и опрокидывания. Свободный выбег требует
отключения регулятора скорости и отдельной миссии.""")
    save(pdf,fig)
    fig = page("Сопоставление режимов", 4)
    for i, mode in enumerate(["noslip", "slip"]):
        path = root/mode/"trajectory_metrics.csv"
        if not path.exists():
            continue
        data = pd.read_csv(path)
        fig.text(.09,.81-.30*i,mode,size=14,color=teal,weight="bold")
        ax = fig.add_axes([.09,.59-.30*i,.82,.18])
        ax.axis("off")
        rows = [[d.mission, f"{d.rmse_v_x:.3f}", f"{d.rmse_psi_dot:.3f}",
                 f"{d.rmse_e_xy:.3f}", f"{d.max_e_xy:.3f}"] for d in data.itertuples()]
        table = ax.table(cellText=rows, colLabels=["Миссия","v, м/с","ω, рад/с","Путь, м","Макс., м"],
                         bbox=[0,0,1,1],cellLoc="center")
        table.auto_set_font_size(False)
        table.set_fontsize(9)
        for (row,col), cell in table.get_celld().items():
            cell.set_facecolor(ink if row==0 else "#edf4f5")
            cell.set_edgecolor("white")
            cell.get_text().set_color("white" if row==0 else ink)
    if (root/"slip"/"trajectory_metrics.csv").exists():
        data = pd.read_csv(root/"slip"/"trajectory_metrics.csv")
        worst = data.loc[data.max_e_xy.idxmax()]
        fig.text(.09,.247,f"Наибольшее отклонение в slip — {worst.max_e_xy:.2f} м ({worst.mission}).",
                 size=10.5, color=orange, weight="bold")
    paragraph(fig,.21,"Ошибки вдоль траектории","""Первые три числовых столбца показывают среднеквадратичные ошибки
скорости, рыскания и положения. Последний столбец — максимальное
расстояние между расчётной и измеренной точками в один момент времени.
При резком разгоне ограничения сцепления и регулятора привода могут
приводить к накоплению значительной ошибки положения.""")
    save(pdf,fig)
