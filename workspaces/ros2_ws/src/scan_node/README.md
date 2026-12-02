# Сценарий сканирования автомобиля

Этот каталог содержит отдельный ROS-пакет `preentend_scan`. Он использует пакеты робота как зависимости; его настройки MoveIt, мир Gazebo с прозрачными стёклами, RViz и логика сканирования находятся здесь.

## Сборка и запуск

Из контейнера ROS 2:

```shell
cd /ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-up-to preentend_scan
source install/setup.bash
ros2 launch preentend_scan preentend_scan.launch.py
```

Launch запускает Gazebo, MoveIt, RViz, окно управления и ноду планировщика.
Дождитесь загрузки и нажмите «Начать сканирование». Остановка захвата
доступна кнопкой «Остановить» или сервисом `/scan/stop`.

Для автоматического цикла доступны параметры `autostart:=true` и
`gui:=false`. Топик `/scan/result` сообщает итог цикла и путь к каталогу.
Команда `make wash SCAN=fresh` из корня проекта использует этот результат
для построения маршрута и запуска мойки в той же сцене Gazebo.

Живые облака обеих камер в RViz ограничены областью `scan_bounds` из
`scan.yaml`. После сканирования RViz показывает итоговое облако. Как только
готов меш, его вершины отображаются отдельным слоем, а итоговое облако
скрывается. Если построение меша завершилось ошибкой, облако остаётся видно.

Результаты по умолчанию сохраняются в `/ros2_ws/scans/scan_.../` и доступны
на хосте в `workspaces/ros2_ws/scans/`. Для каждого прохода сохраняются
`merged_raw.ply`, `measured.ply`, `reconstructed_only.ply`, итоговый
`merged.ply`, отдельные кадры, `waypoints.json` и `manifest.json`.
Планировщик автоматически создаёт рядом `vehicle_mesh.ply`. Время от
готового облака до публикации модели выводится в окне и сохраняется в
`manifest.json` как `model.elapsed_s`. Время работы планировщика
сохраняется отдельно в `model.build_s`.

Путь для результатов и YAML-конфигурацию можно переопределить:

```shell
ros2 launch preentend_scan preentend_scan.launch.py \
  scan_output:=/ros2_ws/scans_test scan_config:=/ros2_ws/src/scan_node/config/scan.yaml
```

Для работы нужен собранный основной workspace с пакетами `preentend_description`, `preentend_controller`, `preentend_gazebo` и `preentend_moveit_config`. Не запускайте одновременно второй Gazebo или второй экземпляр сценария: они будут публиковать конкурирующее время `/clock`.
