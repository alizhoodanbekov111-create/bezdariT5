# bezdariT5 — Unitree Go1, Nav2 + SLAM + ArUco

Кандидат решения T5 (не прошёл интеграционный тест Gazebo/Judge). Ubuntu 22.04, ROS 2 Humble, linux/amd64, Cyclone DDS, CPU, без root при исполнении. Отдельный образ только T5; T1–T4 ранее отправленные проекты не меняются.

## Сборка
В Ubuntu 22.04 с установленным Docker и интернетом для скачивания зависимостей:

```bash
cd bezdariT5
docker build --platform linux/amd64 -t bezdari-t5:local .
docker run --rm --network none bezdari-t5:local ping
```
Ожидается одна строка JSON с `supported_tasks: ["T5"]`. RL в этом образе нет, `self_trained_rl=false`, `preferred_speed_mps=null`. Для запуска используется `/entrypoint.sh T5`, никаких скачиваний при исполнении нет. Не подменяются ROS_DOMAIN_ID и CYCLONEDDS_URI. RMW берётся из окружения (при отсутствии — Cyclone DDS).

## Локальный запуск
Документация: https://github.com/Urika000/go1-simulator-public (README, разделы 1 и 5). В соседней папке:

```bash
git clone https://github.com/Urika000/go1-simulator-public.git
cd go1-simulator-public
export SIM_IMAGE=registry.cookcloud.ru/go1-hackathon-remote-stage/go1-sim:v1.0
docker pull "$SIM_IMAGE"
python3 run_local.py --task T5 --course-width 2.0 --sim-image "$SIM_IMAGE" --participant-image bezdari-t5:local --gui --logs
```
Для второй проверки остановить первый запуск Ctrl+C и изменить `--course-width 2.0` на `1.0`. Без графики использовать `--headless` вместо `--gui`. Lockstep и камеры включаются самим запускателем. Не запускайте вручную второй симулятор.

В другом терминале хоста, подставив имя контейнера Participant из сообщения запуска:

```bash
docker exec -it <participant-container> bash
source /opt/ros/humble/setup.bash
ros2 action list -t
ros2 topic list
ros2 topic echo /odom --once
ros2 run tf2_ros tf2_echo map trunk
ros2 topic echo /aruco/detections
```

Локальный симулятор не содержит Judge. Если публикуется `/goal_pose`, посмотреть его в отдельном терминале и передать ту же позу в Action (не вводить координаты скрытой карты). Пример диагностической цели, только если 1 м впереди свободно:

```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose '{pose: {header: {frame_id: map}, pose: {position: {x: 1.0, y: 0.0, z: 0.0}, orientation: {w: 1.0}}}}' --feedback
```
Для испытания всего публичного курса задайте его реальную конечную позу. В официальном запуске цель принимает Action автоматически. Начальная поза по ТЗ — (0,0,0); `/initialpose` проверяется на соответствие этому контракту. Ненулевая стартовая поза не поддерживается без дополнительной адаптации.

## Архитектура
- `original/odometry_node.py`: неизменённый исходник T4, commit b9dfd3219208669259998021744a9123c7c1a1f1.
- `app/odometry_node.py`: его адаптация. IMU задаёт относительную ориентацию, ICP с KDTree оценивает перенос по /scan; команда только начальное приближение, недостоверный match не интегрирует скорость команды. QoS BEST_EFFORT для совместимости; команда старше 0.5 с не используется. Номинальный таймер 100 Гц; реальная частота требует проверки. /odom и odom→trunk с одинаковым stamp. Сохранено исходное смещение лидара 0.22 м, требующее проверки по публичному TF модели.
- SLAM Toolbox: строит карту на лету и публикует map→odom. Никакой карты в архиве нет.
- `mission.py`: внешний Action принимает цель в map, проверяет достижимость на текущей карте. Делегирует промежуточные frontier-цели и финальную цель штатному Nav2 через внутренний Action. Не управляет скоростью сам. `algorithms.py`: выбор достижимых свободных клеток у границы неизвестного, приоритет близости к цели и штраф за недавно посещённые места.
- Nav2: NavFn A*, Regulated Pure Pursuit, динамические costmaps, перепланирование, footprint и ограничение скорости. `safety.py` фильтрует выход Nav2 по свежести одометрии/лидара и прогнозу swept footprint. Публикует только допустимую скорость или ноль. Лидар не гарантирует обнаружение препятствий на любой высоте; параметры footprint и скорость предварительные.
- `aruco_detector.py` + `aruco_core.py`: пять RGB-каналов, словарь DICT_4X4_50, публикация JSON только при обнаружении в текущем свежем кадре. Без сохранения/перебора идентификаторов. Размер метки, глубина и CameraInfo не нужны для декодирования ID.
- `bringup.py`: запуск процессов, lifecycle manager Nav2, аварийное завершение при выходе ключевого процесса. Все узлы с use_sim_time=true.

## Что проверить до отправки
1. Docker build, ping без сети, `docker image inspect` (linux/amd64), запуск не от root.
2. /clock; /scan; /imu/data; все пять /image_raw; /odom и TF map→odom→trunk; sim-time частота одометрии >=20 Гц (wall-clock `ros2 topic hz` не равна sim-time при замедленной симуляции).
3. Один сервер внешнего `/navigate_to_pose`, состояние active у controller_server, planner_server и bt_navigator. Единственный издатель `/cmd_vel` — velocity_safety.
4. Реальное движение на трассах 2 м и 1 м, в том числе повороты, неизвестные участки и обход препятствий. Подстроить footprint, inflation, порог clearance и скорость по фактической геометрии и логам. При застревании проверить наличие frontier, costmap и safety gate.
5. Внешне проверить положение и yaw в финишной области; SUCCEEDED не гарантирует зачёт. Локальная диагностика ground truth допустима только вне алгоритма, в коде не используется.
6. Проверить реальные метки и отсутствие накопления ID; порог 80% уникальных. Проверить физические контакты: 5 Н в течение 0.02 с, недопустимые контакты лишают 8 баллов при достижении цели. Локальный Simulator не выставляет официальные баллы.
7. Отдельный тест на скрытую карту невозможен; результат 35/35 не гарантирован.

## Тесты без ROS
`python3 -m unittest discover -s tests -v` (numpy, scipy, opencv с aruco, PyYAML). Это проверки синтаксиса, конфигураций, ping, простых карт и синтетических меток; не тест Nav2/Gazebo. Не запускались исходные T2/T3 программы или их модели.

## Отправка
После успешных прогонов создайте отдельный репозиторий T5, закоммитьте исходники, соберите образ и отправьте в выданный Harbor namespace. Используйте адрес, который назначили организаторы, и не перезаписывайте T1–T4. Например `docker tag bezdari-t5:local registry.cookcloud.ru/<namespace>/<repository>:t5`, затем `docker push ...`. В форму укажите ссылку на конкретный commit и digest образа, выведенный push/inspect. Не передавайте учётные данные в git.
