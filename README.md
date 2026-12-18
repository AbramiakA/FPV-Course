# Курсовий проєкт

Дисципліна: Програмно-апаратне забезпечення систем рухомих об'єктів.

Виконала: Абрам'як Анна, ІР-33.

## Завдання

Розробити систему автономного польоту дрона за заданим маршрутом
із побудовою карти, плануванням шляху та обходом перешкод.

Варіант №1:

- маршрут — R01;
- алгоритм — A*;
- евристика — манхеттенська;
- кількість сусідів — 4;
- вага евристики — 1;
- безпечний відступ — 0,5 м;
- гранична швидкість — 0,5 м/с;
- допустима похибка — 0,2 м;
- досліджуваний параметр — гранична швидкість.

## Середовище

- Ubuntu 22.04;
- Python 3.10;
- ROS 2 Humble;
- Gazebo Sim 8.15.0 (Harmonic);
- ArduPilot SITL;
- SLAM Toolbox 2.6.10.

Для запуску потрібне налаштоване середовище ArduPilot
із пакетом ardupilot_gz_bringup та світом maze.

Використані версії:

- ArduPilot: `9256cd77c5819c2578e50e65e179d8adb5c841f3`;
- ardupilot_gz: `8df4dc1726e37504e6fc8b952d02e554cfa3176f`.

Середовище підготовлено відповідно до лабораторної роботи №2.

Додаткові залежності:

    sudo apt install ros-humble-slam-toolbox python3-pytest python3-coverage python3-yaml

## Структура проєкту

- `src/fpv_course/fpv_course/` — програмний код;
- `src/fpv_course/test/` — модульні тести;
- `config/` — конфігурації;
- `scripts/` — скрипти запуску;
- `models/` — модель перешкоди;
- `results/` — результати експериментів і тестів.

Основні модулі:

- `grid_map.py` — обробка карти;
- `planner.py` — планування та згладжування шляху;
- `mission_manager.py` — керування контрольними точками;
- `path_follower.py` — обчислення швидкості;
- `safety_monitor.py` — контроль перешкод;
- `flight_test_node.py` — вузол ROS 2;
- `flight_state.py` — стани місії;
- `handlers/` — обробники станів;
- `logger.py` — збирання результатів;
- `main.py` — запуск і завершення місії.

## Складання

З кореневого каталогу проєкту виконати:

    source /opt/ros/humble/setup.bash
    source "${ARDU_WS:-$HOME/ardu_ws}/install/setup.bash"
    colcon build --symlink-install --packages-select fpv_course
    source install/setup.bash

За замовчуванням використовується workspace `~/ardu_ws`.
Шлях можна змінити через змінну `ARDU_WS`.

## Запуск

Перевірка середовища та готовності системи (T1):

    bash scripts/run_course.sh check
    bash scripts/run_course.sh startup

Політ без додаткових перешкод (T2):

    bash scripts/run_course.sh baseline

Політ зі статичною перешкодою (T3):

    bash scripts/run_course.sh static

Політ зі статичною та динамічною перешкодами (T4, друге демо):

    bash scripts/run_course.sh combined

Політ лише з динамічною перешкодою:

    bash scripts/run_course.sh dynamic

Дослідження граничної швидкості (T5):

    bash scripts/run_course.sh baseline --speed 0.3
    bash scripts/run_course.sh baseline --speed 0.5
    bash scripts/run_course.sh baseline --speed 0.7

Після завершення місії компоненти зупиняються автоматично.
Для дострокового завершення потрібно натиснути Ctrl+C.

## Конфігурація

- `config/mission.yaml` — маршрут і параметри польоту.
- `config/slam.yaml` — параметри SLAM.
- `config/course.rviz` — налаштування RViz.

## Тестування

Після складання пакета з кореневого каталогу виконати:

    python3 -m pytest src/fpv_course/test/test_course.py src/fpv_course/test/test_node.py src/fpv_course/test/test_motion_optimization.py src/fpv_course/test/test_sensor_timing.py -q

Перевірка покриття:

    python3 -m coverage run --source=fpv_course -m pytest src/fpv_course/test/test_course.py src/fpv_course/test/test_node.py src/fpv_course/test/test_motion_optimization.py src/fpv_course/test/test_sensor_timing.py -q
    python3 -m coverage report -m

Усі 68 тестів пройдено успішно. Покриття пакета — 75%.
## Результати

Перевірку T1 пройдено успішно.
Усі польоти завершилися автоматичною посадкою.

| Сценарій | Швидкість, м/с | Точки | Час, с | Макс. похибка, м | Результат |
|---|---:|---:|---:|---:|---|
| T2, T5 | 0,5 | 5/5 | 230,994 | 0,181 | [JSON](results/auto_baseline_20261218_032743_result.json) |
| T3 | 0,5 | 5/5 | 227,397 | 0,179 | [JSON](results/auto_static_20261218_034334_result.json) |
| T5 | 0,3 | 5/5 | 259,996 | 0,169 | [JSON](results/auto_baseline_20261218_035558_result.json) |
| T5 | 0,7 | 5/5 | 233,596 | 0,180 | [JSON](results/auto_baseline_20261218_040909_result.json) |
| Демо 1 | 0,5 | 5/5 | 226,396 | 0,173 | [JSON](results/auto_baseline_20261218_042851_result.json) |
| T4, демо 2 | 0,5 | 5/5 | 247,792 | 0,179 | [JSON](results/auto_combined_20261218_044308_result.json) |

Для T5 зі швидкістю 0,5 м/с використано результат T2.
Час місії наведено за годинником симуляції.

У комбінованому польоті дрон обійшов статичну перешкоду,
зупинився після виявлення динамічної перешкоди,
перебудував шлях і завершив місію.

Результати тестування та польотів збережено в `results/`.

## Використані джерела

- Методичні вказівки до курсового проєкту.
- Початковий приклад керування польотом із лабораторної роботи №2, додаток 1.
- [ROS 2](https://docs.ros.org/en/humble/)
- [ArduPilot](https://ardupilot.org/dev/)
- [ardupilot_gz](https://github.com/ArduPilot/ardupilot_gz)
- [Gazebo](https://gazebosim.org/docs/harmonic/)
- [SLAM Toolbox](https://github.com/SteveMacenski/slam_toolbox)
