# odom_benchmark

Воспроизводимый испытательный стенд многосенсорной одометрии для Gazebo Harmonic / ROS 2 Jazzy.

M11 [протокол](https://github.com/ARDev1161/libodom/blob/documentation/docs/m11_benchmark.md). Четыре робота (TurtleBot3 Waffle Pi, Jackal, Ridgeback, X500) × четыре мира, перебор физических источников и сравнение на одинаковых записях. Ground truth только для оценки.

```bash
python3 -m unittest discover -s benchmark -p 'test_*.py' -v
python3 benchmark/matrix.py --seeds 5 --mode exhaustive --output output/matrix.json
python3 benchmark/worlds.py --output output/worlds
# После установки ROS Jazzy, ros_gz и Mesa:
source /opt/ros/jazzy/setup.bash
bash benchmark/headless_probe.sh
```

Текущий этап: генератор матрицы, четыре процедурных SDF мира, базовый SE(2)/SE(3) evaluator и проверка headless-датчиков. Роботы ещё не запущены; состав источников предварительный. Не считать тесты генератора результатами симуляции. Предыдущие контейнерные CI упали при загрузке Ubuntu apt зеркал, до Gazebo. Теперь пробуем нативный GitHub runner.

Development: dev integration branch, main reserved for reviewed releases. No automatic live robot motion or deployment. Full plan and known limits in AGENTS.md and roadmap.

## Verified hosted feasibility

PR #1 exact CI [46426009434](https://github.com/ARDev1161/odom_benchmark/actions/runs/46426009434): true headless GPU LiDAR/camera/IMU/clock and actual Waffle Pi 0.963 m, 507 truth samples, 5072 joint states, 2029 IMU, 102 scan, 288 camera frames. Native runner, no GPU requirement demonstrated for this profile. Four-world run is next, not yet verified. No estimator accuracy measured yet.
