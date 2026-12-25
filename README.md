# Настройка окружения

## Docker

> **Если Docker уже есть то можно ничего отсюда не делать, за исключением 4 пункта**

1. Удаляем полностью Docker если он есть:
```shell
sudo apt remove $(dpkg --get-selections docker.io docker-compose docker-compose-v2 docker-doc docker-buildx podman-docker containerd runc | cut -f1)
```

2. Настраиваем репозиторий:
```shell
# Add Docker's official GPG key:
sudo apt update
sudo apt install ca-certificates curl
sudo install -m 0755 -d /etc/apt/keyrings
sudo curl -fsSL https://download.docker.com/linux/ubuntu/gpg -o /etc/apt/keyrings/docker.asc
sudo chmod a+r /etc/apt/keyrings/docker.asc

# Add the repository to Apt sources:
sudo tee /etc/apt/sources.list.d/docker.sources <<EOF
Types: deb
URIs: https://download.docker.com/linux/ubuntu
Suites: $(. /etc/os-release && echo "${UBUNTU_CODENAME:-$VERSION_CODENAME}")
Components: stable
Architectures: $(dpkg --print-architecture)
Signed-By: /etc/apt/keyrings/docker.asc
EOF

sudo apt update
```

3. Устанавливаем последнюю версию:
```shell
sudo apt install docker-ce docker-ce-cli containerd.io docker-buildx-plugin docker-compose-plugin
```

4. Добавляем пользователя в группу docker для доступа без `sudo`:
```shell
sudo groupadd docker
sudo usermod -aG docker $USER
newgrp docker
```

## NVIDIA Container Toolkit

```shell
# Configure the repository
curl -fsSL https://nvidia.github.io/libnvidia-container/gpgkey | sudo gpg --dearmor -o /usr/share/keyrings/nvidia-container-toolkit-keyring.gpg \
    && curl -s -L https://nvidia.github.io/libnvidia-container/stable/deb/nvidia-container-toolkit.list | \
    sed 's#deb https://#deb [signed-by=/usr/share/keyrings/nvidia-container-toolkit-keyring.gpg] https://#g' | \
    sudo tee /etc/apt/sources.list.d/nvidia-container-toolkit.list \
    && \
    sudo apt-get update

# Install the NVIDIA Container Toolkit packages
sudo apt-get install -y nvidia-container-toolkit
sudo systemctl restart docker

# Configure the container runtime
sudo nvidia-ctk runtime configure --runtime=docker
sudo systemctl restart docker

# Verify NVIDIA Container Toolkit
docker run --rm --runtime=nvidia --gpus all nvcr.io/nvidia/cuda:12.8.0-base-ubuntu24.04 nvidia-smi
```

# Работа с репозиторием

1. Клонируем репозиторий:
```shell
git clone git@github.com:mazhugich-labs/preentend.git
cd preentend
```

## Доступ к файловой системе из Isaac Sim

```shell
setfacl -m u:1234:rwx workspaces/isaac_sim_ws
setfacl -d -m u:1234:rwx workspaces/isaac_sim_ws
setfacl -d -m u:$(id -u):rwx workspaces/isaac_sim_ws
```

> С этими настройками **workspaces/isaac_sim_ws** доступна в контейнере **isaac_sim**, а **workspaces/ros2_ws** в контейнере **ros2**

## Запуск контейнера ROS 2

Из корня репозитория:

```shell
make ros2-up
make ros2-enter
```

Для остановки только контейнера ROS 2 выполните на хосте `docker compose stop ros2`.

## Проверка мойки в Gazebo

Из корня репозитория запустите `make wash`. Gazebo откроет сцену без
автомобиля, RViz покажет рабочую ячейку. Выберите модель в окне управления
и нажмите **Старт**. В той же сцене система добавит автомобиль, выполнит
сканирование, построит сглаженный меш и маршрут, затем запустит мойку.

Во время скана RViz показывает кадры камер и точки внутри рабочей области.
Итоговое облако видно, пока строится меш. После успешного построения его
заменяет полупрозрачная серо-голубая оболочка по вершинам модели.

- `make wash CAR=car_golf` выбирает Volkswagen Golf в списке по умолчанию.
- `make wash GUI=false AUTO=1 CAR=car_golf` запускает цикл с новым сканом без окон.
- `make wash SCAN=latest` открывает последний завершённый скан. Нажмите
  **Запустить**, чтобы выполнить мойку без повторного сканирования. Если
  завершённых сканов ещё нет, откроется сценарий с выбором автомобиля.
- Чтобы открыть конкретный скан, укажите `SCAN=scans/имя_скана`. Путь
  отсчитывается от `/ros2_ws` внутри контейнера.
- `make wash SCAN=latest REGENERATE=1` пересчитывает декартов маршрут по текущему мешу.
- `make wash SNAKE=0` использует отдельные проходы. По умолчанию строится
  непрерывная змейка с сухим переходом между верхом с торцами и боковиной.
- `make wash SPEED=50` начинает цикл на 50% от номинальной скорости. По умолчанию
  установлено 100%. Регулятор **Скорость приводов** меняет скорость обоих роботов
  от 10 до 100% на рабочих проходах и переходах без пересчёта маршрута.
- `RATE` задаёт темп симуляции Gazebo. Значение по умолчанию — `1.0`.

При `SNAKE=1` до старта выберите режим движения в окне нового или сохранённого
скана. Между верхом и боковинами струя выключается во всех трёх режимах.

| Режим боковин | `SIDE_MODE` | Как строится маршрут |
|---|---|---|
| Непрерывное движение v1 — Давид | `david_v1` | Только цельный проход. Если он не получился, мойка не запускается. |
| Прерывное движение v1 — Егор | `egor_v1` | По умолчанию. Сначала цельный проход. Если рука не может его пройти, разрешены переходы без воды между участками. |
| Непрерывное движение v2 — Егор | `egor_v2` | Планировщик подбирает положение кареток, высоту и наклон инструмента для каждой руки. У края рельса форсунка может поворачиваться до 38° по горизонтали. Запасной режим — Егор v1. |

При сканировании обе руки синхронно идут по прямой в пространстве суставов.
Перед отправкой каждого движения MoveIt проверяет обе руки вместе с шагом
до 1 см по рельсу и 0,012 рад по суставам. При коллизии движение блокируется.

Во время мойки MoveIt использует оболочку скана с отступом 20 см.
Это даёт 5 см запаса относительно границы датчика контакта Gazebo (15 см).
Планировщик может сместить инструмент относительно исходного маршрута в RViz.
Два интервала подачи воды в журнале означают один проход по верху и торцам
и один по боковинам. Между проходами возможен переход через исходную позу.

Например, `make wash CAR=car_008 SIDE_MODE=egor_v2` выбирает третий режим.
Для повторной проверки на том же скане используйте `make wash SCAN=latest SIDE_MODE=david_v1`.
С `GUI=false AUTO=1` выбранный режим применяется без открытия окна.

При автоматическом переходе к мойке клиент ждёт ответ сервиса `/rinse/start`
или подтверждение через `/rinse/status` с идентификатором текущего запуска.
Если за 10 секунд нет ни одного подтверждения, клиент повторяет запрос
до двух раз. Все попытки используют один скан и один цикл движения.
При явном отказе или ошибке планирования автоматического перезапуска нет.
Если связь не восстановилась, перед повторной мойкой проверьте состояние
симуляции. Чтобы использовать тот же скан, укажите путь из строки «Скан»
в параметре `SCAN`.

Сканы сохраняются в `workspaces/ros2_ws/scans/scan_…/` на хосте. Файл
`merged.ply` содержит итоговое облако, `vehicle_mesh.ply` — сглаженную модель,
а `rinse_snake.json` или `rinse_plan.json` — маршрут в зависимости от `SNAKE`.
Для повторной мойки достаточно каталога с итоговым облаком. Если модель
автомобиля записана в `manifest.json`, Gazebo восстановит этот автомобиль.

При первом запуске нужные ROS-пакеты собираются автоматически. Для запуска
с окнами используются настройки X11 контейнера ROS 2. Нажмите **Выход**,
закройте окно управления или нажмите Ctrl+C, чтобы остановить цикл,
закрыть Gazebo и RViz и завершить ноды этой мойки.

# Работа с ROS 2

Команды ниже выполняются **в контейнере ROS 2**. Рабочее пространство хоста `workspaces/ros2_ws` смонтировано в контейнер по пути `/ros2_ws`. Образ содержит ROS 2 Jazzy, MoveIt 2, Gazebo и `gz_ros2_control`.

## Сборка рабочего пространства

```shell
cd /ros2_ws
colcon build --symlink-install
source install/setup.bash
```

Для сборки пакета вместе с зависимостями можно использовать, например:

```shell
colcon build --symlink-install --packages-up-to preentend_moveit_config
source install/setup.bash
```

В новом терминале снова выполните `source /ros2_ws/install/setup.bash`. После добавления файлов, изменения `CMakeLists.txt` или `package.xml` пересоберите пакеты. `--symlink-install` создает символические ссылки на уже существующие файлы в пакете, что убирает необходимость в постоянной сборке при изменении старых файлов.

## Пакеты и сценарии запуска

> Основные пакеты симуляции описаны в [docs/ros2_packages.md](docs/ros2_packages.md). У пакетов сканирования и мойки есть отдельные инструкции по ссылкам в таблице.

| Пакет | Назначение |
| --- | --- |
| `preentend_description` | Xacro/URDF, геометрия и просмотр модели в RViz |
| `preentend_controller` | Конфигурация `ros2_control`, контроллеры левой и правой рук с линейными осями |
| `preentend_gazebo` | Мир Gazebo и запуск симуляции с созданием модели робота |
| `preentend_moveit_config` | SRDF, планирование MoveIt, конфигурация RViz и запуск с mock или Gazebo |
| `gazebo_cars` | Статичные модели машин для Gazebo, их создание и удаление в мире |
| [`preentend_scan`](workspaces/ros2_ws/src/scan_node/README.md) | Сканирование автомобиля в Gazebo, фильтрация и публикация облаков |
| [`preentend_trajectory_planner`](workspaces/ros2_ws/src/preentend_trajectory_planner/README.md) | Сглаженная 3D-модель из облака и декартов маршрут мойки |
| [`preentend_wash`](workspaces/ros2_ws/src/preentend_wash/README.md) | Проверка движений в MoveIt, выполнение маршрута и подача воды |

Запускайте **один** из следующих сценариев в отдельном терминале после сборки и `source install/setup.bash`.

### Просмотр модели без контроллеров

```shell
ros2 launch preentend_description preentend_rviz2_display.launch.py
```

Этот запуск поднимает `robot_state_publisher`, `joint_state_publisher` и RViz. Он предназначен для просмотра модели; контроллеры и MoveIt не запускаются.

### MoveIt с mock-оборудованием

```shell
ros2 launch preentend_moveit_config preentend_moveit_fake.launch.py
```

Запускаются `ros2_control_node` с `mock_components/GenericSystem`, `joint_state_broadcaster`, два контроллера траекторий, `move_group` и MoveIt RViz. Контроллеры принимают команды без Gazebo. Публикацию `/joint_states` обеспечивает `joint_state_broadcaster`.

### MoveIt с Gazebo

```shell
ros2 launch preentend_moveit_config preentend_moveit_gazebo.launch.py
```

Запускаются Gazebo с миром `preentend_gazebo/worlds/empty.sdf`, публикация описания робота, создание модели в Gazebo, `gz_ros2_control`, контроллеры, мосты `/clock` и топиков камер, облака точек камер, `move_group` и MoveIt RViz. В этом сценарии узлы используют симуляционное время.

Для проверки состояния контроллеров в другом терминале контейнера:

```shell
source /ros2_ws/install/setup.bash
ros2 control list_controllers
```

## Файлы конфигурации

- `preentend_controller/config/ros2_controllers.yaml` задаёт `joint_state_broadcaster` и контроллеры `left_arm_controller`/`right_arm_controller`.
- `preentend_moveit_config/config/moveit_controllers.yaml` связывает контроллеры MoveIt с действиями `FollowJointTrajectory`.
- `preentend_moveit_config/config/ompl_planning.yaml` задаёт OMPL и обработку траекторий перед выполнением.
- `preentend_moveit_config/srdf/preentend.srdf` задаёт группы `left_arm` и `right_arm` и исключения из проверки самостолкновений.

Вспомогательные launch-файлы `_ros2_control.launch.py` и `_moveit_common.launch.py` используются сценариями выше. Первый выбирает оборудование через `hardware_plugin`: `mock_components/GenericSystem` по умолчанию или `gz_ros2_control/GazeboSimSystem` при запуске с Gazebo.

### Размещение автомобиля в сценарии мойки

Запустите основной сценарий через `make wash` или `tools/wash_demo.sh`
с включённым GUI. В окне «Роботизированная мойка» выберите автомобиль,
переместите его на плане мышью или задайте X и Y, поверните колесом
или полем Yaw и при необходимости измените масштаб. Координаты заданы
в метрах в системе world, угол в интерфейсе задан в градусах.

Кнопка «Импорт STL / OBJ…» добавляет Z-up модель с выбором единиц.
Импорт сохраняется в `/ros2_ws/cars` без материалов. Положение и масштаб
применяются к визуальной модели Gazebo и коллизионной модели MoveIt до
сканирования. Автомобиль должен помещаться в область сканирования
[-3, 3] × [-1.4, 1.4] × [0, 2.5] м. Поза сохраняется в манифесте скана
для последующего воспроизведения мойки.

После обновления пересоберите `preentend_wash` и обновите Docker-образ
при использовании импорта STL/OBJ. Для старых сканов без сохранённой
позы используются исходные положения моделей.
