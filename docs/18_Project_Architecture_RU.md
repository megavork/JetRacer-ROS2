# Архитектура проекта JetRacer ROS 2

## Расшифровка аббревиатур и сокращений

В этом документе используются следующие сокращения:

| Сокращение | Расшифровка | Назначение в проекте |
|---|---|---|
| ROS | Robot Operating System | Среда для обмена данными и запуска распределённых узлов. Проект использует ROS 2 Foxy. |
| ROS 2 | Robot Operating System 2 | Вторая версия ROS с DDS-транспортом и современным API. |
| DDS | Data Distribution Service | Промежуточный слой передачи сообщений между узлами ROS 2. |
| QoS | Quality of Service | Настройки надёжности, глубины очереди и долговечности транспортного потока. |
| TF / TF2 | Transform Library / Transform Library 2 | Система координат, описывающая взаимное положение частей робота во времени. |
| URDF | Unified Robot Description Format | Формат описания геометрии, сочленений и датчиков робота. |
| Xacro | XML Macros | Расширение XML для генерации параметризуемого URDF. |
| YAML | YAML Ain't Markup Language | Формат конфигурационных файлов проекта. |
| Nav2 | Navigation2 | Навигационный стек ROS 2 для карт, локализации, построения маршрута и управления движением. |
| SLAM | Simultaneous Localization and Mapping | Одновременное построение карты и оценка положения робота. |
| AMCL | Adaptive Monte Carlo Localization | Монте-Карловская локализация робота на уже известной карте. |
| EKF | Extended Kalman Filter | Расширенный фильтр Калмана для объединения одометрии и данных IMU. |
| IMU | Inertial Measurement Unit | Инерциальный измерительный модуль: угловая скорость и линейное ускорение. |
| AHRS | Attitude and Heading Reference System | Система определения ориентации и курса по датчикам инерции. |
| LIDAR / LiDAR | Light Detection and Ranging | Лазерный дальномер для измерения расстояния до объектов вокруг робота. |
| RRT | Rapidly-exploring Random Tree | Быстро растущий случайный деревообразный алгоритм планирования маршрута. |
| RRT* | Rapidly-exploring Random Tree Star | Оптимизирующий вариант RRT с поиском более короткого и гладкого локального маршрута. |
| YOLO | You Only Look Once | Семейство нейросетей обнаружения объектов по одному проходу кадра. В проекте используется YOLO11. |
| YOLO11 | You Only Look Once, 11th generation | Версия модели YOLO, используемая для семантического восприятия. |
| TensorRT | Tensor Runtime | NVIDIA-среда оптимизации и запуска нейросетевых моделей на GPU Jetson. |
| GPU | Graphics Processing Unit | Графический процессор, ускоряющий нейросетевой вывод и обработку изображений. |
| CSI | Camera Serial Interface | Интерфейс подключения камеры к Jetson. |
| CPU | Central Processing Unit | Центральный процессор. |
| MCU | Microcontroller Unit | Микроконтроллер RP2040 на плате управления JetRacer. |
| PWM | Pulse Width Modulation | Широтно-импульсная модуляция для управления сервоприводом и моторами. |
| INA219 | Integrated Circuit Model INA219 | Измеритель напряжения и тока по шине I2C. |
| I2C | Inter-Integrated Circuit | Двухпроводная шина связи с датчиками и периферией. |
| UART | Universal Asynchronous Receiver/Transmitter | Последовательный асинхронный интерфейс обмена данными. |
| USB | Universal Serial Bus | Универсальная последовательная шина для камеры, LiDAR и сервисных подключений. |
| SDK | Software Development Kit | Набор библиотек и инструментов разработки. |
| API | Application Programming Interface | Программный интерфейс для вызова функций и взаимодействия компонентов. |
| TTS | Text to Speech | Синтез речи из текста. |
| ASR | Automatic Speech Recognition | Автоматическое распознавание речи. |
| VAD | Voice Activity Detection | Определение наличия речевой активности и границ фразы. |
| Vosk | Open-source speech recognition toolkit | Локальный движок распознавания речи. Здесь используется офлайн-модель Vosk. |
| RViz2 | ROS Visualization 2 | Инструмент визуализации ROS 2 для карт, TF, топиков и траекторий. |
| RQT | ROS Qt GUI Tools | Набор графических инструментов для анализа и управления ROS 2. |
| Foxglove | Foxglove Studio/Bridge | Веб-клиент телеметрии и WebSocket-мост к ROS 2. |
| Gazebo | Gazebo Simulator | Среда физического моделирования робота. В проекте используется Gazebo Harmonic. |
| GZ / ROS-GZ | Gazebo / ROS-Gazebo bridge | Названия и типы сообщений Gazebo привязываются к стандартным ROS 2-топикам. |
| Twist | geometry_msgs/Twist | ROS-сообщение с линейной и угловой скоростью. |
| Pose | geometry_msgs/Pose | Положение и ориентация в координатной системе. |
| PoseStamped | geometry_msgs/PoseStamped | Позиция с временной меткой и идентификатором системы координат. |
| Odometry | nav_msgs/Odometry | Положение, ориентация и скорости робота относительно кадра одометрии. |
| LaserScan | sensor_msgs/LaserScan | Массив лазерных дистанционных измерений. |
| Detection2DArray | vision_msgs/Detection2DArray | Массив двумерных детекций объектов с классами и ограничивающими рамками. |
| Ackermann | Ackermann steering | Тип рулевого управления, при котором передние колёса поворачиваются по геометрии Аккермана. |
| MPC | Model Predictive Control | Управление по предиктивной модели с оптимизацией команды на горизонт прогнозирования. |
| OCV | Open-Circuit Voltage | Измеренное напряжение АКБ без подключения к нагруженному состоянию. |
| SDF | Simulation Description Format | Формат описания мира и физических объектов Gazebo. |
| CUDA | Compute Unified Device Architecture | Платформа NVIDIA для параллельных вычислений на GPU. |
| CMake | Cross-platform Make | Система генерации и запуска сборки исходного кода. |
| `ament_cmake` | Ament CMake build convention | Формат ROS 2-пакета с CMake-сборкой. |
| `ament_python` | Ament Python build convention | Формат ROS 2-пакета с Python-сборкой через setuptools. |
| BT | Behavior Tree | Дерево поведенческих действий, выполняемое Nav2. |
| Action | Action-based ROS interface | Асинхронная операция с goal, feedback и result в ROS 2. |
| Goal | Navigation / action goal | Целевая задача или позиция, передаваемая Action-серверу. |
| Waypoint | Way point | Отдельная промежуточная точка маршрута. |
| JSON | JavaScript Object Notation | Формат структурированных текстовых данных. |
| WebSocket | Full-duplex web communication protocol | Двусторонний сетевой протокол для передачи телеметрии Foxglove. |
| Jetson Nano | NVIDIA Jetson Nano | Встраиваемый вычислительный модуль проекта. |
| L4T | Linux for Tegra | ОС-уровень Jetson от NVIDIA. |
| Odom / Odometry | Odometry | Данные о перемещении и скорости от колёсной одометрии или EKF. |
| Odom0 / IMU0 | Sensor slots in EKF configuration | Именованные входы фильтра `robot_localization`: первый источник одометрии и IMU. |
| RPM | Revolutions Per Minute | Обороты в минуту, используется в низкоуровневой документации моторов. |
| BOM | Bill of Materials | Перечень комплектующих и деталей проекта. |
| TF frame | Coordinate frame / TF coordinate system | Один из идентификаторов системы координат в TF-графе. |
| `map` | TF map frame | Глобальная карта навигации. Обычно фиксирована для данной сессии. |
| `odom` | TF odometry frame | Непрерывный локальный фрейм положения от одометрии или EKF. |
| `base_link` / `base_footprint` | TF base frames | Связанные с корпусом фреймы; в проекте канонический фрейм наземного основания — `base_footprint`. |
| `imu_link` | TF IMU frame | Система координат датчика инерции. |
| `camera_link` | TF camera frame | Система координат камеры. |
| `lidar_link` | TF LiDAR frame | Система координат лазерного дальномера. |

## 1. Назначение и общая архитектура

Проект реализует автономного робота JetRacer на основе ROS 2. Стек разделён на независимые узлы, которые общаются через именованные топики, параметры, системы координат TF и Action-сервисы Nav2.

Основные вычислительные и аппаратные функции распределены так:

```mermaid
flowchart TB
    Camera[CSI-камера] --> Perception[Восприятие]
    LiDAR[RP-LiDAR] --> Safety[Локальная безопасность]
    MCU[RP2040] --> Hardware[Аппаратный мост]

    subgraph Perception[Слой восприятия]
        YOLO[YOLO Detection]
        Lane[Lane Following]
    end

    subgraph Decisions[Слой принятия решений]
        Nav2[Nav2]
        RRT[RRT* Planner]
        Semantic[Semantic Behavior]
        Voice[Voice Commander]
    end

    subgraph Safety[Слой безопасности]
        Collision[Collision Assurance]
        Slip[Slip Monitor]
        Supervisor[Safety Supervisor]
        Thermal[Thermal Monitor]
    end

    Hardware -->|/imu, /odom_raw, /battery_state| EKF[EKF robot_localization]
    EKF -->|/odom| Perception
    EKF -->|/odom| Decisions

    Camera --> YOLO
    Camera --> Lane
    YOLO --> Semantic

    Lane -->|cmd_vel_lane| Mux[twist_mux]
    Semantic -->|cmd_vel_behavior| Mux
    RRT -->|cmd_vel_rrt| Mux
    Nav2 -->|cmd_vel_nav| NavBridge[Адаптер Ackermann]
    NavBridge -->|cmd_vel_nav_steer| Mux
    Voice -->|Целевая PoseStamped| Nav2

    LiDAR --> Collision
    LiDAR --> RRT
    Slip -->|/control/slipping| Supervisor
    Collision -->|cmd_vel_safety и /control/collision_blocked| Mux
    Collision --> Supervisor
    Thermal -->|/diagnostics| Supervisor
    MCU -->|BatteryState и DiagnosticArray| Supervisor

    Mux -->|/cmd_vel| Hardware
    Hardware -->|Серийный протокол| MCU
```

Архитектура включает семь основных контуров:

1. Аппаратный ввод и управление двигателями.
2. Оценка положения через одометрию и IMU.
3. Обработка изображения камеры.
4. Навигация по карте или в локальном пространстве.
5. Голосовые и ручные команды оператора.
6. Семантическая и аппаратная безопасность.
7. Приоритизированный выбор финальной команды движения.

## 2. Структура пакетов ROS 2

Проект находится в каталоге `src/`. Каждый пакет имеет собственные launch-файлы, исполняемые узлы, конфигурацию и зависимости.

| Пакет | Тип сборки | Основная роль |
|---|---|---|
| `jetracer_bringup` | `ament_cmake` | Компоновка всего запуска, мультиплексор команд, общая конфигурация |
| `jetracer_hardware` | `ament_cmake` | Серийный мост RP2040, LiDAR, OLED, калибровка |
| `jetracer_localization` | `ament_cmake` | Запуск EKF-фильтра и локализации |
| `jetracer_navigation` | `ament_cmake` | Nav2, RRT*, преобразование команд, multipoint navigation |
| `jetracer_lane_following` | `ament_cmake` | Lane Following, Stanley или MPC-контроллер |
| `jetracer_perception` | `ament_cmake` | Камера, YOLO, классическое цветовое и объектное отслеживание |
| `jetracer_behavior` | `ament_python` | Семантические остановки, защита от столкновения, supervision |
| `jetracer_teleop` | `ament_cmake` | Управление клавиатурой и джойстиком |
| `jetracer_voice` | `ament_cmake` | VAD, ASR, TTS и голосовые цели Nav2 |
| `jetracer_description` | `ament_cmake` | URDF/Xacro, joints и статические TF |
| `jetracer_gazebo` | `ament_cmake` | Симуляция Gazebo и мосты в ROS 2 |

Большинство пакетов собираются через `ament_cmake`. Пакет `jetracer_behavior` использует `ament_python` и исполняемые console scripts.

## 3. Типы launch-профилей

Главные точки запуска находятся в `src/jetracer_bringup/launch/`:

- `jetracer.launch.py` запускает аппаратную базу робота;
- `autonomy.launch.py` запускает камеру, lane following, YOLO и поведенческий стек;
- `nav.launch.py` запускает Nav2 с сохранённой картой;
- `slam.launch.py` запускает Cartographer или SLAM Toolbox;
- `slam_nav.launch.py` объединяет SLAM и Nav2;
- `sentinel.launch.py` запускает диагностический вариант с защитными узлами;
- `visualize.launch.py` запускает визуализацию RViz2.

Конфигурация выполняется централизованно через [main_config.yaml](08_Central_Configuration.md), а конкретные подсистемы читают свои YAML-файлы в каталогах `config/` соответствующих пакетов.

## 4. Аппаратный узел и протокол с RP2040

Основной узел находится в [jetracer_serial_node.cpp](../src/jetracer_hardware/src/jetracer_serial_node.cpp).

Он взаимодействует с микроконтроллером по USB/UART-порту, который обычно называется `/dev/ttyACM0`.

### Подписки

| Топик | Тип сообщения | Назначение |
|---|---|---|
| `/cmd_vel` | `geometry_msgs/msg/Twist` | Финальная команда линейной и рулевой скорости |

В проекте интерпретация поля `angular.z` отличается от классической дифференциальной платформы: это **угол руля в радианах**, а не угловая скорость.

### Публикации

| Топик | Тип сообщения | Назначение |
|---|---|---|
| `/imu` | `sensor_msgs/msg/Imu` | Ориентация, угловая скорость и линейное ускорение |
| `/odom_raw` | `nav_msgs/msg/Odometry` | Сырая позиция и скорости по одометрии |
| `/battery_state` | `sensor_msgs/msg/BatteryState` | Напряжение, ток и оценка заряда АКБ |
| `/motor/lvel` | `std_msgs/msg/Int32` | Измеренная скорость левого двигателя |
| `/motor/rvel` | `std_msgs/msg/Int32` | Измеренная скорость правого двигателя |
| `/motor/lset` | `std_msgs/msg/Int32` | Заданная скорость левого двигателя |
| `/motor/rset` | `std_msgs/msg/Int32` | Заданная скорость правого двигателя |
| `/joint_states` | `sensor_msgs/msg/JointState` | Положение задних колёсных joints |
| `/diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` | Serial-связь, датчики и аппаратное состояние |

Аппаратный узел дополнительно выполняет следующие безопасные действия:

- обнуляет команду при потере свежих данных;
- ограничивает скорость в первые 30 секунд запуска;
- ограничивает ускорение линейной скорости;
- ограничивает максимальный угол руля;
- отправляет нулевую команду перед закрытием serial-порта;
- поддерживает режим `dry_run`, в котором физические записи в serial-порт запрещены.

## 5. Локализация

EKF запускается пакетом `jetracer_localization`.

Фильтр объединяет:

- `/odom_raw` как наблюдение положения и линейной скорости;
- `/imu` как наблюдение orientation yaw и yaw-rate;
- позицию и orientation в двумерном кадре.

Конфигурация находится в [ekf.yaml](../src/jetracer_localization/config/ekf.yaml).

Результирующий топик `/odom` является каноническим источником движения для:

- lane following;
- Nav2;
- RRT*;
- SLAM;
- телеметрии и RViz2.

EKF публикует TF-связь:

```text
odom -> base_footprint
```

Напрямую публиковать второй поток `/odom` не следует: узел `odom_pose_to_odometry.py` намеренно не устанавливается при активном EKF.

## 6. Камера и восприятие

### 6.1 CSI-камера

Камера gscam публикует:

| Топик | Тип | Назначение |
|---|---|---|
| `csi_cam_0/image_raw/compressed` | `sensor_msgs/msg/CompressedImage` | Кадры для lane following и YOLO |
| `csi_cam_0/camera_info` | `sensor_msgs/msg/CameraInfo` | Калибровочная матрица и параметры линзы |

### 6.2 Lane Following

Узел `lane_following_node.py` подписан на кадр камеры, `CameraInfo` и `/odom`.

Он публикует:

| Топик | Тип | Назначение |
|---|---|---|
| `cmd_vel_lane` | `geometry_msgs/msg/Twist` | Команда совместимости для `twist_mux` |
| `drive_lane` | `ackermann_msgs/msg/AckermannDriveStamped` | Команда с линейной скоростью и углом руля |
| `lane_following/status` | `std_msgs/msg/String` | Состояние системы |
| `lane_following/confidence` | `std_msgs/msg/Float32` | Уверенность детектора полосы |
| `lane_following/waypoints` | `std_msgs/msg/Float32MultiArray` | Waypoints в системе камеры или в мире |
| `lane_following/path` | `nav_msgs/msg/Path` | Глобальная/локальная траектория для RViz2 |
| `lane_following/path_viz` | `geometry_msgs/msg/PoseArray` | Визуализация вектора движения |
| `lane_following/debug_image/compressed` | `sensor_msgs/msg/CompressedImage` | Отладочный кадр |

Lane Following поддерживает два контроллера:

- Stanley controller использует поперечное отклонение и heading error;
- MPC решает локальную задачу управления на горизонте прогнозирования.

Безопасная конфигурация имеет `start: false`, поэтому узел не начинает движение сразу после запуска.

### 6.3 YOLO Detection

Узел `yolo_detection.py` принимает compressed image и запускает YOLO-модель.

Выходные топики:

| Топик | Тип | Назначение |
|---|---|---|
| `perception/yolo_detections` | `vision_msgs/msg/Detection2DArray` | Классы и bounding boxes |
| `perception/yolo_debug/compressed` | `sensor_msgs/msg/CompressedImage` | Кадр с нарисованными детекциями |
| `perception/yolo_fps` | `std_msgs/msg/Float32` | Частота inference |

Модель по умолчанию получает имя `yolo11n-best.engine`, которое загружается из пакета при физическом запуске на Jetson с TensorRT/CUDA.

## 7. Семантическое поведение

Узел `semantic_behavior.py` подписан на `perception/yolo_detections`.

Если обнаружен заданный класс, например `stop`, и ограничивающая рамка занимает достаточную долю кадра, узел переходит в состояние остановки:

- публикует нулевой `Twist` на `cmd_vel_behavior`;
- удерживает остановку заданное время;
- входит в cooldown для предотвращения постоянного toggling;
- затем снова оценивает входящие детекции.

В конфигурации задано:

- порог размера рамки;
- длительность остановки;
- длительность cooldown;
- название искомого класса.

## 8. Навигация и SLAM

### 8.1 Nav2

Launch-файл `nav.launch.py` запускает узлы Nav2:

- `map_server` загружает сохранённую карту;
- `amcl` локализует робота на карте;
- `planner_server` строит глобальный маршрут;
- `controller_server` создаёт локальные команды движения;
- `behavior_server` выполняет аварийные и восстановительные behavior-actions;
- `bt_navigator` выполняет Behavior Tree миссии;
- `lifecycle_manager_navigation` управляет активацией managed nodes.

Контроллер выводит обычный Nav2 `Twist`:

```text
cmd_vel_nav
  linear.x  = линейная скорость
  angular.z = угловая скорость yaw
```

Адаптер [cmd_vel_to_steering_node.cpp](../src/jetracer_navigation/src/cmd_vel_to_steering_node.cpp) преобразует yaw-rate в угол руля:

$$
\delta = \operatorname{atan}\left(\frac{\omega_z L}{v}\right)
$$

где:

- $\delta$ — угол поворота руля;
- $\omega_z$ — угловая скорость Nav2;
- $L$ — колесная база;
- $v$ — линейная скорость.

Результат публикуется как `cmd_vel_nav_steer`.

### 8.2 SLAM

Проект поддерживает два backend:

- SLAM Toolbox для `slam_toolbox`;
- Cartographer с конфигурацией `jetracer.lua`.

Оба получают:

- `/scan`;
- `/odom`;
- TF-древо;
- опционально IMU и время симуляции.

Публикуют:

- occupancy grid map;
- TF-связь `map -> odom`;
- обновления карты для RViz2.

### 8.3 Multipoint navigation

Узел `multipoint_nav.py` принимает:

- `/clicked_point` для добавления точки маршрута;
- `/initialpose` для сброса начального положения;
- опционально `rtabmap/initialpose` для пересылки начального pose.

Он публикует:

- MarkerArray визуальных точек маршрута;
- Navigation2 Goal через action `navigate_to_pose`.

Цель передается последовательно по каждому waypoint. После неудачи узел может повторить одну цель перед переходом к следующей.

### 8.4 RRT* local planner

Узел `rrt_star_planner.py` принимает `/scan` и строит локальную occupancy grid вокруг робота.

Он публикует:

| Топик | Назначение |
|---|---|
| `cmd_vel_rrt` | Команда локального управления |
| `rrt_star/local_grid` | Локальная карта препятствий |
| `rrt_star/path` | Построенная траектория |
| `rrt_star/markers` | Визуализация узлов и точек плана в RViz2 |

Планировщик имеет приоритет выше lane following, поэтому локально обнаруженные препятствия могут перекрыть визуальное движение.

## 9. Приоритизация команд движения

Финальный выбор команды выполняется `twist_mux` по [twist_mux.yaml](../src/jetracer_bringup/config/twist_mux.yaml).

Приоритеты расположены от самого важного к самому низкому:

| Источник | Топик | Приоритет | Timeout |
|---|---|---:|---:|
| Безопасность и аппаратная остановка | `cmd_vel_safety` | 255 | 0.2 c |
| Ручное управление | `cmd_vel_teleop` | 10 | 0.1 c |
| Семантическое поведение | `cmd_vel_behavior` | 8 | 0.3 c |
| RRT* | `cmd_vel_rrt` | 6 | 0.5 c |
| Lane Following | `cmd_vel_lane` | 5 | 0.3 c |
| Классическое vision-управление | `cmd_vel_vision` | 4 | 0.5 c |
| Nav2 | `cmd_vel_nav_steer` | 3 | 0.5 c |

`twist_mux` remapит финальный выход в `/cmd_vel`, который подписан аппаратным узлом.

Если один источник перестаёт публиковать сообщения, timeout освобождает его и допускает подачу команды от следующего источника.

```mermaid
sequenceDiagram
    participant Source as Источник движения
    participant Mux as twist_mux
    participant HW as jetracer_serial_node
    participant MCU as RP2040

    Source->>Mux: Публикует Twist с приоритетом
    Mux->>Mux: Сравнивает приоритет и возраст сообщения
    Mux->>HW: Публикует финальный Twist в /cmd_vel
    HW->>HW: Watchdog, ramp, лимиты и clamping
    HW->>MCU: Отправляет бинарную velocity frame
```

## 10. Система безопасности

### 10.1 Collision Assurance

Узел `collision_assurance.py` подписан на:

- `/scan`;
- `/cmd_vel`;
- TF-связь LiDAR с `base_footprint`.

Он проверяет конус впереди робота. При объекте ближе заданного порога публикует:

- нулевой `cmd_vel_safety`;
- `/control/collision_blocked = true`.

Ширина конуса и минимальная дистанция задаются параметрами в `behavior.yaml`.

### 10.2 Slip Monitor

Узел `slip_monitor.py` получает:

- `/imu` для yaw-rate;
- `/odom_raw` для odometry yaw-rate и скорости.

Если divergence превышает порог при движении, публикуется:

```text
/control/slipping = true
```

### 10.3 Safety Supervisor

Узел `safety_supervisor.py` агрегирует:

- низкое напряжение батареи;
- критическую температуру или ошибки thermal monitor;
- аппаратную ошибку serial-связи;
- wheel slip;
- collision block;
- stale timeout входных потоков;
- активность ручного управления.

При любой hard-fault он публикует нулевой `cmd_vel_safety` с приоритетом 255.

При teleop soft-fault может быть временно подавлен, но hard-fault для аппаратной связи или столкновения остаётся активным.

### 10.4 Thermal Monitor

Узел `thermal_monitor.py` публикует системные diagnostics с уровнем:

- OK;
- WARN;
- ERROR.

Входные данные поступают из системного температуры узла Jetson или соответствующего компонента. `SafetySupervisor` читает поле температуры и преобразует критическую диагностику в hard-fault по конфигурации.

## 11. Ручное управление

### Клавиатурный teleop

Узел `teleop_key.py` принимает клавиатурные команды и публикует `cmd_vel_teleop`.

- неявная остановка не должна прятать источник; узел периодически сигнализирует остановку;
- ручное управление имеет приоритет ниже safety, но выше всех автономных режимов.

### Джойстик

Узел `teleop_joy.py` подписан на топик `joy` типа `sensor_msgs/msg/Joy`.

Настраиваемые параметры:

- ось линейной скорости;
- ось рулевого угла;
- кнопка deadman;
- частота публикации;
- ограничения масштаба скорости.

Deadman-кнопка является обязательной: отсутствие сигнала активности переводит узел в stop и освобождает `twist_mux` для нижеприоритетных источников.

## 12. Голосовое управление

Пакет `jetracer_voice` содержит несколько независимых модулей:

- `vad.py` определяет присутствие речи;
- `tts_en.py` и `tts_cn.py` синтезируют английский или китайский текст;
- `voice_commander.py` распознаёт фразы локально через Vosk;
- `iat.py` и `aiui.py` являются дополнительными speech-компонентами.

Основная цепочка voice navigation:

```mermaid
sequenceDiagram
    participant Mic as USB-микрофон
    participant Vosk as voice_commander/Vosk
    participant Goal as /goal_pose
    participant BT as Nav2 BT Navigator

    Mic->>Vosk: Аудиочанки
    Vosk->>Vosk: VAD и распознавание текста
    Vosk->>Goal: PoseStamped в frame map
    Goal->>BT: Запуск NavigateToPose
    BT->>BT: Global plan + local control
```

При распознанной фразе с ключевым словом `kitchen` узел публикует `PoseStamped` с координатами кухни и фреймом `map`. Nav2 получает goal и формирует маршрут до цели.

## 13. TF-граф проекта

Итоговая важная карта координат:

```text
map
 └── odom
      └── base_footprint
           ├── base_link
           ├── imu_link
           ├── camera_link
           ├── lidar_link
           ├── rear_left_wheel_joint
           └── rear_right_wheel_joint
```

Назначение связей:

- `robot_state_publisher` публикует статический URDF-граф;
- EKF публикует или поддерживает `odom -> base_footprint`;
- SLAM или Nav2-локализация публикует `map -> odom`;
- аппаратный узел может публиковать raw odom TF при включённой опции;
- Gazebo bridge публикует TF симулируемого робота.

Все датчики должны указывать корректный `header.frame_id`. Collision Assurance, Lane Following и Nav2 используют эти фреймы для преобразования координат через TF2.

## 14. Слои конфигурации

Конфигурация разделена по уровням:

1. Launch-файлы определяют, какие узлы запускаются.
2. [main_config.yaml](../src/jetracer_bringup/config/main_config.yaml) задаёт общие параметры subsystem nodes.
3. Пакетные YAML-файлы задают параметры одного пакета.
4. Конкретные launch-аргументы переопределяют значение на время запуска.

Важные общие аргументы:

| Аргумент | Назначение |
|---|---|
| `start_base` | Запуск аппаратуры, EKF и `twist_mux` |
| `start_camera` | Запуск CSI-камеры |
| `start_lidar` | Запуск RP-LiDAR |
| `start_yolo` | Запуск узла YOLO |
| `start_rrt` | Запуск локального RRT* |
| `safe_mode` | Ограничение автономной скорости |
| `dry_run` | Запрет записи в serial-порт |
| `debug_mode` | Включение отладочных изображений |
| `use_sim_time` | Использование времени Gazebo вместо системного времени |
| `use_rviz` | Запуск RViz2 |

## 15. Gazebo и симуляция

Launch-файл `jetracer_gazebo/launch/simulation.launch.py` запускает:

- Gazebo world;
- модель JetRacer;
- физические joint-связи;
- camera, LiDAR и IMU sensors;
- bridge между Gazebo и ROS 2.

Основные мосты в [ros_gz_bridge.yaml](../src/jetracer_gazebo/config/ros_gz_bridge.yaml):

| ROS 2 topic | Gazebo topic | Направление |
|---|---|---|
| `/cmd_vel` | `/jetracer/cmd_vel` | ROS -> Gazebo |
| `/odom` | `/jetracer/odom` | Gazebo -> ROS |
| `/tf` | `/jetracer/tf` | Gazebo -> ROS |
| `/joint_states` | `/jetracer/joint_states` | Gazebo -> ROS |
| `/csi_cam_0/image_raw` | `/jetracer/camera/image_raw` | Gazebo -> ROS |
| `/csi_cam_0/camera_info` | `/jetracer/camera/camera_info` | Gazebo -> ROS |
| `/scan` | `/jetracer/scan` | Gazebo -> ROS |
| `/imu/data` | `/jetracer/imu` | Gazebo -> ROS |
| `/clock` | `/clock` | Gazebo -> ROS |

При `use_sim_time:=true` узлы получают тактовое время Gazebo вместо системного времени хоста.

## 16. Основные потоки данных

### Поток движения lane following

```text
CSI camera
  -> csi_cam_0/image_raw/compressed
  -> lane_following_node
  -> cmd_vel_lane
  -> twist_mux
  -> cmd_vel
  -> jetracer_serial_node
  -> RP2040
  -> моторы и руль
```

### Поток навигации Nav2

```text
map + AMCL + LiDAR / odometry
  -> planner_server
  -> bt_navigator
  -> controller_server
  -> cmd_vel_nav
  -> cmd_vel_to_steering
  -> cmd_vel_nav_steer
  -> twist_mux
  -> cmd_vel
  -> jetracer_serial_node
```

### Поток локализации

```text
RP2040
  -> odom_raw
  -> EKF
  -> odom
  -> odom -> base_footprint TF
  -> lane following / Nav2 / SLAM

RP2040 IMU
  -> imu
  -> EKF
```

### Поток семантической остановки

```text
CSI camera
  -> YOLO detection
  -> vision_msgs/Detection2DArray
  -> semantic_behavior
  -> cmd_vel_behavior
  -> twist_mux priority 8
  -> cmd_vel
  -> аппаратная остановка
```

### Поток аппаратной остановки

```text
BatteryState / Diagnostics / Slip / LiDAR
  -> Safety Supervisor или Collision Assurance
  -> cmd_vel_safety priority 255
  -> twist_mux
  -> нулевой Twist
  -> jetracer_serial_node
  -> RP2040
```

## 17. Практические точки диагностики

Для анализа графа узлов можно проверять:

- `ros2 node list` для активных узлов;
- `ros2 topic list -t` для типов топиков;
- `ros2 topic hz <topic>` для частоты потока;
- `ros2 topic echo <topic>` для данных;
- `ros2 topic info -v <topic>` для publisher/subscriber QoS;
- `ros2 action list -t` для Nav2 actions;
- `ros2 param list` для параметров узла;
- `ros2 run tf2_tools view_frames` или RViz2 для TF-графа;
- `ros2 control` для состояния контроллеров, если соответствующий control stack установлен;
- `/diagnostics` для связи serial-порта, температуры и аппаратных ошибок.

Для безопасной проверки сначала следует использовать `dry_run:=true` или автономный запуск с `start:=false`, чтобы не отправлять реальную движущуюся команду моторам.
