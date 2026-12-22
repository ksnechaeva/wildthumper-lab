# Wild Thumper с шестью приводами манипулятора

Лабораторная работа по раздельному управлению мобильной базой и рукой. Целевая среда: Ubuntu 22.04, ROS 2 Humble, Gazebo Harmonic (gz-sim8), ArduPilot Rover SITL, MAVProxy, RViz2. Локально на macOS проверены генерация описаний и геометрия с Python 3.12.9 и NumPy 2.5.1. 22.12.2026 в Docker Desktop 29.8.1 собраны ArduPilotPlugin (f116b035) и Rover SITL (1ebd4d99) из учебного репозитория. colcon build завершился успешно (1 пакет), check_urdf прочитал дерево, gz sdf -k вернул Valid. Проверка SDF выводит предупреждение о лишнем provide_feedback внутри ode в исходной модели. Автоматическая проверка в Docker прошла: измерены движение базы, поворот, остановка, одновременное движение базы и руки, движение всех шести суставов, возврат домой и TF. Численные результаты приведены в TEST_RESULTS.md. Графические окна Gazebo и RViz2 ещё предстоит проверить отдельно.

## Что взято из учебного проекта

[asmaslov/ros2_ws, 5b143ec](https://github.com/asmaslov/ros2_ws/tree/5b143ecdd626c21a7156915a66c328a966fe4a56) содержит несколько независимых упражнений. В этом workspace один пакет. Из basic_robot перенесена папка models/wildthumper с авторством Rhys Mainwaring. Параметры wildthumper.parm сохранены. Файл sitl-start.sh адаптирован для собранного Rover без отладчика и дополнительных окон карты и горизонта. Лицензия basic_robot в исходном package.xml не заполнена. Исходные права на модель и ресурсы сохраняются.

В учебной Puma560 есть подвижная привязка к миру и основание массой 8 кг. Здесь используется упрощённая рука массой 327 г. Шесть осей Z, Y, Y, Z, Y, Z отвечают за поворот, плечо, локоть и запястье. Генератор src/mobile_manipulator/generate.py считывает SDF базы и добавляет arm_mount на высоте половины толщины плиты над её центром. Вместо заблокированного сустава IMU задано фиксированное соединение с тем же положением. Физика работает в SDF. URDF содержит дерево и визуальную геометрию для RViz2.

- models содержит модель и материалы. В build/mobile_manipulator/description при сборке появляются base.sdf, lab.sdf и robot.urdf.
- launch/lab.launch.py запускает Gazebo, мост, robot_state_publisher и RViz2 с rviz/lab.rviz.
- scripts/arm.py внутри пакета задаёт плавные переходы по времени симуляции. scripts/check_motion.py сравнивает одометрию и измеренные углы.
- Корневые scripts и Dockerfile готовят среду. Оба внешних проекта загружаются по ссылкам на коммиты из учебного Git-дерева вне workspace.

## Mac с Docker Desktop

Запустите Docker Desktop. Понадобятся сеть и свободное место под сборку ROS, Gazebo, OpenCV и ArduPilot. При остатке 11 ГиБ рекомендую сначала увеличить запас хотя бы до 30 ГиБ. Это оценка для планирования. Образ linux/amd64 использует эмуляцию на Apple Silicon и программный OpenGL. Скорость может быть ниже реального времени.

Из корня проекта в Терминале Mac запустите

```bash
./scripts/mac.sh
```

Скрипт использует готовый образ wild-lab:humble, если он имеется. Для принудительной пересборки используйте ./scripts/mac.sh --rebuild. Первая сборка долгая. В ходе неё выполняются тест геометрии, полный colcon build, check_urdf и gz sdf -k. Сохраните вывод для видео. После появления сообщения x11vnc откройте в Finder через Cmd+K адрес vnc://127.0.0.1:5909 и введите одноразовый пароль из терминала. Порт опубликован только на loopback Mac. Если нужен логин, выберите подключение по паролю VNC. Терминал Mac оставьте открытым. В Ubuntu появятся три xterm с рабочим каталогом /lab. Окна можно двигать с Alt и левой кнопкой мыши.

Для автоматической проверки без GUI запустите `./scripts/mac.sh --verify`. Скрипт проверяет heartbeat MAVLink, ROS-обратную связь и TF, подаёт команды движения через MAVProxy и измеряет реальное положение робота, поворот, остановку и движение шести суставов. Логи сохраняются в ../wildthumper-runtime.log.

## Сборка в Ubuntu

Перечень пакетов и шаги установки приведены в Dockerfile. Используются [Gazebo Harmonic](https://gazebosim.org/docs/harmonic/install_ubuntu/) и [мост для Humble](https://gazebosim.org/docs/harmonic/ros_installation/) из репозитория OSRF. Не устанавливайте параллельно стандартный мост Humble для Fortress. В готовом образе зависимости собраны. Для отдельной Ubuntu с установленными зависимостями выполните из корня проекта

```bash
bash scripts/dependencies.sh
source /opt/ros/humble/setup.bash
python3 scripts/test_model.py
colcon build
source install/setup.bash
check_urdf build/mobile_manipulator/description/robot.urdf
GZ_SIM_RESOURCE_PATH="$PWD/src/mobile_manipulator/models" gz sdf -k build/mobile_manipulator/description/lab.sdf
```

Скрипт dependencies.sh использует отдельный каталог ~/.wildthumper. Для чистой сборки возьмите свежий клон. Установленные ресурсы можно найти командой `ros2 pkg prefix --share mobile_manipulator`.

## Запуск в трёх терминалах Ubuntu

1. `./scripts/start_sim.sh` открывает сцену. Приблизьте робота колёсиком. Для проверки только исходной базы используйте `./scripts/start_sim.sh base_only:=true` и второй терминал. После проверки завершите оба процесса перед полным запуском. Для запуска без окон добавьте `headless:=true`.
2. `./sitl-start.sh` запускает SITL и интерактивный MAVProxy. Дождитесь связи с Rover и готовности EKF. При lock_step симуляция может ждать SITL.
3. `./scripts/demo_arm.sh demo` выполняет один цикл примерно за 20 секунд модельного времени. `./scripts/demo_arm.sh loop` повторяет его. Ctrl+C завершает отправку команд, после чего `./scripts/demo_arm.sh home` плавно возвращает руку. Запускайте только один источник команд руки.

### MAVProxy

Следующие команды предназначены только для симулятора. Сначала проверьте настройки входов. Ожидаются RCMAP_ROLL=1, RCMAP_THROTTLE=3 и нейтрали 1500. В wildthumper.parm назначены выходы левых и правых моторов 73 и 74. Это отдельные от входов настройки. При расхождении остановите тест до уточнения каналов.

```text
param show RCMAP*
param show RC1_TRIM
param show RC3_TRIM
param show SERVO1_FUNCTION
param show SERVO3_FUNCTION
mode MANUAL
rc 1 1500
rc 3 1500
arm throttle
```

Дождитесь ARMED. При первом отказе Arm: Accels inconsistent дождитесь окончания калибровки IMU/EKF, затем снова выполните arm throttle. При повторном отказе посмотрите сообщения PreArm и `status`, не отключайте проверки. Вводите команды по одной и наблюдайте эффект. Вперёд `rc 3 1580`, небольшой поворот `rc 1 1560`, прямо `rc 1 1500`, стоп `rc 3 1500`. Короткий задний ход после остановки `rc 3 1420`, затем снова нейтраль. Движение вперёд, поворот и остановка с этими значениями подтверждены автоматическим тестом. Задний ход отдельно не проверялся.

### Проверка

В третьем терминале после запуска SITL выполните

```bash
source scripts/env.sh
ros2 node list
ros2 topic list
ros2 topic echo /clock --once
ros2 topic info /joint_states
ros2 topic echo /joint_states --once
ros2 topic hz /joint_states
# Ctrl+C
ros2 run tf2_ros tf2_echo base_link arm_6_link
# Ctrl+C
```

В RViz2 проверьте RobotModel и TF. Ожидается статус OK и движение звеньев относительно footprint. Перемещение по миру видно в Gazebo. В RViz2 корень привязан к базе. При движении запустите в третьем терминале

```bash
ros2 run mobile_manipulator check_motion.py &
./scripts/demo_arm.sh loop
```

В MAVProxy подайте газ. Проверка ищет изменение координат более 3 см и угла хотя бы одного сустава более 0,08 рад в общем интервале около секунды. Вывод берётся из /model/wildthumper/odometry и /joint_states. Проверка не оценивает качество поворота и устойчивость. Для этого посмотрите сбоку на корпус, колёса и основание руки.

### Остановка

В MAVProxy по очереди выполните `rc 3 1500`, `rc 1 1500`, дождитесь остановки, затем `disarm`. В третьем терминале остановите loop и выполните home, пока SITL ещё работает. Затем Ctrl+C во втором и первом терминалах. Для второго дубля повторите три команды запуска. В конце закройте контейнер через Ctrl+C в терминале Mac. Логи внутри одноразового контейнера при удалении пропадут.
