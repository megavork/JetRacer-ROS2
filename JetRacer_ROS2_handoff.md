# JetRacer ROS 2 — контекст для продолжения

## Устройство и ПО
- Waveshare JetRacer ROS AI Kit: Jetson Nano, RP2040, энкодеры, INA219, OLED, MPU9250.
- Jetson: Ubuntu 20.04.6 (Focal), ARM64/aarch64, L4T R32.6.1.
- Проект: [CagriCatik/JetRacer-ROS2](https://github.com/CagriCatik/JetRacer-ROS2), commit `06a0ba6`.
- Авторы проекта рассчитали запуск ROS 2 Foxy в Docker. Репозиторий на Jetson: `~/JetRacer-ROS2`; в контейнере: `/workspaces/JetRacer-ROS2`; контейнер: `jetracer_workspace`.
- Подключиться: `sudo docker exec -it jetracer_workspace bash`. В контейнере: `source /opt/ros/foxy/setup.bash` и `source /workspaces/JetRacer-ROS2/install/setup.bash`.

## Что уже установлено и исправлено
- Root-раздел SD расширен примерно до 59 GB; ранее было около 34 GB свободно.
- Docker-образ проекта успешно собран; `colcon build` собрал 11 ROS-пакетов.
- Порядок apt-зависимостей Dockerfile исправляли из-за отсутствующих Universe/ROS-пакетов и конфликта пакетов rosdep; для pip закрепляли `importlib-metadata==8.5.0` и `packaging==24.2`.
- Первоначально ROS публиковал неверную батарею (`0.01 V`, позже `-0.038 V`) из serial frame. Банки показывали по 4.12 V.
- I²C scan bus 1 находил `0x3c`, `0x40`, `0x41`. Чтение INA219: адрес `0x41`, регистр напряжения `0x5e 0xca` ≈ 12.132 V; конфигурация `0x39 0x9f`. Адрес `0x40` отдавал нули.
- Пользователь вручную изменил `src/jetracer_hardware/src/jetracer_serial_node.cpp`, чтобы читать напряжение INA219 (`/dev/i2c-1`, `0x41`) и публиковать его в BatteryState; пересобрал пакет. Это пользовательская локальная правка, не подтверждена коммитом.
- Проверенный `/battery_state`: `voltage: 12.092 V`, `percentage: 0.8589`, `power_supply_health: 1` (GOOD), current `-0.011 A` (ток по-прежнему из serial и не проверен).
- `/diagnostics`: Serial Connection `Port Open`, Sensor Stream `Healthy` (около 0.018 s), Battery Health `Battery Healthy`, напряжение около 12.08 V, thermal должен быть перепроверен. Safety supervisor публиковал braking при отсутствии команды (`Command Heartbeat: Timed Out`).
- Найдены/рекомендованы Python-фиксы Foxy/Python 3.8: в `thermal_monitor.py` добавить `from __future__ import annotations` после module docstring; в `oled_node.py` и `safety_supervisor.py` нормализовать байтовый `status.level` перед сравнениями. Пользователь показал, что нормализация есть в safety supervisor и все четыре узла видны (`jetracer_hardware`, `oled_node`, `safety_supervisor`, `thermal_monitor`). Нужно подтвердить, что исправлены остальные места и узлы не падают.
- RP2040 доступен через TinyUSB interfaces 00 и 02. Интерфейс 00 используется для MCU, interface 02 — LiDAR по документации Waveshare. Номера `/dev/ttyACM*` меняются при переподключении/перезагрузке; ориентироваться на `/dev/serial/by-id/usb-TinyUSB_TinyUSB_Device_123456-if00` и `...-if02`, а не на ACM-номер. Текущая ссылка `if02` после перезагрузки указывала на `/dev/ttyACM1`.
- Подключённый LiDAR — Waveshare RPLIDAR A1M8. ROS-драйвер в контейнере `ros-foxy-rplidar-ros 2.0.2-1focal.20230527.084840` (SDK 1.12.0) читал S/N `BDD699F6C9E59AD2C5E59CF741043412`, firmware 1.29, hardware rev 7, health status 0 (OK). При явном `scan_mode:=Standard` скан не стартовал (`Cannot start scan: 80008000`); прямой запуск `rplidar_composition` без параметра `scan_mode` опубликовал `/scan` примерно на 7.24 Hz.
- В `src/jetracer_hardware/launch/lidar.launch.py` пользователь оставил стабильный serial path `...-if02` и убрал передачу `scan_mode` драйверу. После сообщения пользователя, что правка готова, обычный запуск через `ros2 launch` и rebuild не подтверждены отдельно; проверить перед SLAM.
- Sensor stream и IMU данные RP2040 выглядели правдоподобно. Нули расширенных RP2040 diagnostics сами по себе не доказывают несовместимую прошивку.
- `teleop_key.py` сначала не был executable; пользователь применил `chmod +x`, после чего телоуправление работало на `speed:=0.05`, `turn:=0.10`. Колёса крутились медленно и пользователь подтвердил, что работает. Проверка торможения/реверса/сервопривода не зафиксирована.

## Важная безопасность
- Не снижать battery thresholds и не обходить safety supervisor.
- Не запускать автономное движение, пока не проверены торможение, рулевое управление, thermal diagnostics и текущая локальная правка.
- Для первых моторных тестов: отключить зарядку, поднять и закрепить ведущие колёса, держать руки подальше; при неисправности остановить teleop и отключить питание.
- Ошибочные команды ROS Foxy: `ros2 topic echo --once` здесь не поддерживается; используйте `ros2 topic echo ...`, подождите, остановите Ctrl+C.
- В Docker `git` выдавал dubious ownership. Хеш проверен на хосте от пользователя `jetson`; не нужно глобально менять `safe.directory`.

## Следующая цель: проверить штатный запуск LiDAR, затем SLAM
- Сначала в контейнере выполнить `colcon build --packages-select jetracer_hardware --symlink-install`, подключить `install/setup.bash` и запустить обычный launch без переопределения порта:
  ```bash
  ros2 launch jetracer_hardware lidar.launch.py
  ```
- Проверить `ros2 param get /rplidar_node serial_port` (должен быть путь `...-if02`) и `ros2 topic hz /scan`. Если данные публикуются стабильно, проверить LaserScan в RViz и TF `base_footprint` → `laser_link`; до SLAM убедиться в живой odometry.
- Если USB mapping изменился, сначала посмотреть `ls -l /dev/serial/by-id/`; `if02` — постояннее, чем `/dev/ttyACM*`. Не передавать вручную старый ACM-номер.
- После этих проверок начать ручное построение карты:
  ```bash
  ros2 launch jetracer_bringup jetracer.launch.py
  ros2 launch jetracer_hardware lidar.launch.py
  ros2 launch jetracer_navigation slam.launch.py slam_backend:=slam_toolbox
  ```
  Двигаться только вручную, на малой скорости и широкими дугами (Ackermann не разворачивается на месте). В RViz Fixed Frame `map`; после построения сохранить:
  ```bash
  mkdir -p /workspaces/JetRacer-ROS2/maps
  ros2 run nav2_map_server map_saver_cli -f /workspaces/JetRacer-ROS2/maps/home
  ```
- Только после проверки карты настраивать Nav2. Использовать сохранённую карту и проводить первые тесты в свободной зоне под присмотром.
- Горизонтальный 2D LiDAR ненадёжен для лестниц, стекла, низких препятствий, животных и людей; оградить лестницы и не оставлять машину автономно.

## Полезные ссылки
- [Проект и Quick Start](https://github.com/CagriCatik/JetRacer-ROS2/tree/06a0ba62e3167296fd3178c8c133c023e960d300)
- [Руководство SLAM/Nav2](https://github.com/CagriCatik/JetRacer-ROS2/blob/06a0ba62e3167296fd3178c8c133c023e960d300/docs/05_Navigation_and_SLAM.md)
- [Запуск LiDAR](https://github.com/CagriCatik/JetRacer-ROS2/blob/06a0ba62e3167296fd3178c8c133c023e960d300/src/jetracer_hardware/launch/lidar.launch.py)
