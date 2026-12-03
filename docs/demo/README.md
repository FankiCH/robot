# Argus — автономный контроллер Webots

Эта папка содержит материалы отдельного автономного контроллера Webots и результаты его стендовых прогонов. Основной актуальный сценарий проекта — ROS 2 Jazzy + Nav2 + Webots R2025a; см. корневой [README](../../README.md) и [инструкции ROS](../../ROS.md). Таблица проверок ниже — сохранённый снимок более раннего этапа разработки и не описывает текущие сквозные ROS-прогоны.

Для запуска автономного контроллера откройте `Start-Argus.cmd` и нажмите Enter. В сценарии появятся заграждение и тестовый человек. После тревоги клавиша I убирает человека, C возобновляет патруль в автономном режиме.

Для ROS 2 Jazzy установите зависимости из [ROS.md](../../ROS.md). Из корня проекта в Ubuntu 24.04 выполните:

```bash
source /opt/ros/jazzy/setup.bash
(cd ros2_ws && colcon build --packages-select argus)
bash tools/start-argus-ros.sh patrol rviz:=true
```

Скрипт сам собирает пакет в отдельном каталоге кэша. Для запуска без окна Webots добавьте `gui:=false rviz:=false`. В ROS режиме C подтверждает получение тревоги, I убирает тестового человека, затем R запрашивает продолжение. Остановку в ROS можно запросить из терминала:

```bash
ros2 topic pub --once /argus/command std_msgs/msg/String "{data: stop}"
ros2 topic pub --once /argus/command std_msgs/msg/String "{data: patrol.start}"
ros2 topic pub --once /argus/command std_msgs/msg/String "{data: alarm.ack}"
ros2 topic pub --once /argus/command std_msgs/msg/String "{data: alarm.resume}"
ros2 run tf2_ros tf2_echo map base_link
ros2 lifecycle get /amcl
ros2 lifecycle get /controller_server
ros2 action info /navigate_to_pose
ros2 topic hz /argus/rgb/front/image
ros2 topic echo /argus/mode
ros2 topic echo /argus/events
ros2 topic echo /cmd_vel
```

## Устройство

```text
Webots → ArgusDriver → /odom, TF odom → base_link, /clock, /scan, RGB и depth
robot_state_publisher → TF base_link → датчики
AMCL (карта + /scan) → TF map → odom
argus_mission → /navigate_to_pose → NavFn (A*) и DWB → /cmd_vel_nav
/cmd_vel_nav или /cmd_vel_manual → argus_safety → /cmd_vel → ArgusDriver
ArgusDriver → /argus/people → argus_mission → /argus/events → argus_evidence → /argus/alert_image
```

Начальная поза AMCL — (−5,85 м, −3,80 м, 0 рад). Драйвер строит одометрию по энкодерам и изменению курса IMU. Для торможения argus_safety опрашивает лидар, ToF в направлении движения и контактные бамперы. Лидар выдаёт 720 измерений, передний и задний ToF дают карты 100×100 и 8×8. Остановка через ROS является программной.

Четыре перспективные камеры 480×270 смотрят по направлениям front, left, rear, right. Горизонтальный угол камеры 105°, номинальное перекрытие 15°. Высота над основанием 1,15 м задаётся через `cameraHeight` в PROTO. Мачта включена в коллизионную модель. Нижняя граница изображения пересекает горизонтальный пол примерно в 1,57 м от объектива при отсутствии наклона. Это расчёт геометрии, фактическое поле на полу отдельно не измерялось.

Локальные изображения, CSV-журналы и логи отдельных прогонов в переносимую копию не включены. Актуальные топики камер и способы просмотра данных приведены в корневом README.

RViz настроен на подписанную сетку `/argus/rgb/mosaic`, кадр последней тревоги `/argus/alert_frame`, точки маршрута, карту, скан и оценку AMCL. Каждый RGB-поток доступен также отдельно.

## Проверки

Команда для прогонов Webots из PowerShell: `powershell -ExecutionPolicy Bypass -File tools/Start-Argus.ps1 -Scene patrol -Verify -FullPatrol`. Для стендов используйте `-Scene lidar -Verify` и `-Scene depth -Verify`.

| Пункт | Результат | Наблюдение |
| --- | --- | --- |
| A | PASS standalone и тесты / NOT RUN чистая сборка ROS | 12 unittest. Контроллер C пересобран, складской сценарий и оба стенда прошли. |
| B | NOT RUN | WSL из рабочей сессии возвращает `Wsl/E_ACCESSDENIED`. На стороне владельца предыдущий запуск не нашёл Jazzy. Docker и команды ROS 2 в рабочей сессии недоступны. |
| C | PASS частично / NOT RUN сквозной ROS | Стенд C подтвердил пять направлений (`camera_views=0x1f`). `python ros2_ws/tests/check_webots.py` подтвердил rear recognition, совпадение timestamp и frame_id Image/CameraInfo и 12,5 Гц времени симуляции на всех четырёх потоках при шаге 16 мс. Это реальный Webots и тестовая замена ROS-транспорта, а не DDS. Тревога при перекрытии отдельно не проверена. |
| D | FAIL по целевой скорости / NOT RUN Nav2 | Standalone: 12 посещений точек, 2,28 м за 4 секунды по одометрии на первом прямом участке, около 0,57 м/с. Текущие ограничения ниже 1,11 м/с. |
| E | PASS частично / NOT RUN замер торможения | В standalone заграждение появилось в 5,50 с, отклонение от линии маршрута 1,207 м, контактов 0. Стенд ToF проверил остановки спереди, сзади и для планки. Метки обнаружения, нулевой команды и физической остановки отдельно не записывались. |
| F | PASS standalone / NOT RUN ROS | В 28,24 с оператор получил один JPEG с передней камеры, после выхода человека зарегистрированы новые посещения точек. Раздельные подтверждение и продолжение реализованы в ROS, сквозной прогон отсутствует. |
| G | PASS standalone / NOT RUN ROS | Два складских прогона использовали разные каталоги. Проверка повторного запуска ROS и владельцев TF не проведена. |

Тесты на Windows без ROS: установите Python с NumPy и OpenCV, затем в корне проекта выполните `$env:PYTHONPATH='ros2_ws/src/argus'; python -m unittest discover -s ros2_ws/tests -v`.
