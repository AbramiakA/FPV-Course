# Курсовий проєкт

Дисципліна: Програмно-апаратне забезпечення систем рухомих об'єктів.

Виконала: Абрам'як Анна, ІР-33.

## Завдання

Реалізувати автономний політ дрона за заданим маршрутом,
побудову карти, планування шляху та обхід перешкод.

Варіант №1:

- алгоритм — A*;
- маршрут — R01;
- евристика — мангеттенська відстань;
- кількість сусідів — 4;
- безпечний відступ — 0,5 м;
- максимальна швидкість — 0,5 м/с;
- допустима похибка — 0,2 м;
- досліджуваний параметр — максимальна швидкість.

## Використані технології

- Ubuntu 22.04
- Python 3.10
- ROS 2 Humble
- Gazebo Harmonic
- ArduPilot SITL
- SLAM Toolbox
- pytest, coverage

Для запуску потрібне налаштоване середовище ArduPilot
з пакетом ardupilot_gz_bringup та світом maze.

За замовчуванням використовується каталог ~/ardu_ws.
За потреби шлях можна змінити через змінну ARDU_WS.

## Структура проєкту

- `src/fpv_course/fpv_course/` — основний код;
- `src/fpv_course/test/` — модульні тести;
- `config/` — конфігураційні файли;
- `scripts/` — скрипти запуску та додавання перешкоди;
- `models/` — модель перешкоди;
- `results/` — результати експериментів і тестів.

Основні файли:

- `grid_map.py` — робота з картою;
- `planner.py` — планування та згладжування шляху;
- `mission_manager.py` — проходження контрольних точок;
- `path_follower.py` — обчислення швидкості;
- `safety_monitor.py` — перевірка перешкод;
- `flight_test_node.py` — основний вузол ROS 2;
- `flight_state.py` — стани місії;
- `handlers/` — обробники станів місії;
- `logger.py` — збереження результатів;
- `main.py` — запуск і завершення роботи вузла.

## Складання проєкту

З кореневого каталогу проєкту виконати:

```bash
source /opt/ros/humble/setup.bash
source "${ARDU_WS:-$HOME/ardu_ws}/install/setup.bash"
colcon build --symlink-install --packages-select fpv_course
source install/setup.bash
```

## Запуск

Перевірка середовища:

```bash
bash scripts/run_course.sh check
```

T1 — перевірка запуску системи:

```bash
bash scripts/run_course.sh startup
```

T2 — політ без додаткових перешкод:

```bash
bash scripts/run_course.sh baseline
```

T3 — політ зі статичною перешкодою:

```bash
bash scripts/run_course.sh static
```

T4 — політ з динамічною перешкодою:

```bash
bash scripts/run_course.sh dynamic
```

T5 — дослідження максимальної швидкості:

```bash
bash scripts/run_course.sh baseline --speed 0.3
bash scripts/run_course.sh baseline --speed 0.5
bash scripts/run_course.sh baseline --speed 0.7
```

Параметри польоту можна змінити у файлі `config/mission.yaml`,
параметри SLAM — у `config/slam.yaml`.

Після завершення польоту система зупиняється автоматично.
Для дострокової зупинки потрібно натиснути Ctrl+C.

## Тестування

Для запуску тестів після складання проєкту:

```bash
cd src/fpv_course
python3 -m pytest test/test_course.py test/test_node.py -v
```

Перевірка покриття коду:

```bash
python3 -m coverage run --source=fpv_course -m pytest test/test_course.py test/test_node.py -v
python3 -m coverage report -m
```

Усі 39 тестів пройдено успішно.
Загальне покриття пакета fpv_course — 73%.

## Результати

| Сценарій | Швидкість, м/с | Пройдено точок | Результат |
|---|---:|---:|---|
| T2 | 0,5 | 5/5 | Успішно |
| T3 | 0,5 | 5/5 | Успішно |
| T4 | 0,5 | 5/5 | Успішно |
| T5 | 0,3 | 5/5 | Успішно |
| T5 | 0,7 | 5/5 | Успішно |

Для дослідження швидкості 0,5 м/с використано результати T2.

Детальні результати польотів і тестування збережено
в каталозі `results/`.

Польоти виконано до автоматизації запуску та винесення
тайм-аутів у конфігурацію. Значення параметрів не змінювалися.
Автоматичний запуск і зупинку перевірено окремо.

## Використані джерела

- Методичні вказівки до курсового проєкту.
- Початковий приклад керування польотом з методичних вказівок до лабораторної роботи №2, додаток 1.
- [ROS 2](https://docs.ros.org/en/humble/)
- [ArduPilot](https://ardupilot.org/dev/)
- [Gazebo](https://gazebosim.org/docs/harmonic/)
- [SLAM Toolbox](https://github.com/SteveMacenski/slam_toolbox)
