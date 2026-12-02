# turtlebot3-mirea

Учебный проект, РТУ МИРЭА.

Робот TurtleBot3 Burger в симуляторе Gazebo едет прямо и плавно разгоняется. Скорость, которую получает робот, сначала проходит через фильтр нижних частот (ФНЧ), написанный на Verilog. Программа Verilator превращает фильтр в модель на C++, а модель вызывается из узла ROS 2, который управляет роботом.

Почти всё взято готовым: робот и симуляция от ROBOTIS, фильтр из открытой библиотеки ZipCPU, обвязка модели из примеров Verilator. Своего кода около 20 строк, каждая правка показана ниже вместе с местом, откуда она взята.

> **Статус на 03.12.2026.** Стенд собран в Lima на MacBook (Apple M4), обе части работают. Результаты в [разделе 8](#результаты), файлы в папке [`results/`](results/).

## Содержание

1. [Задача](#1-задача)
2. [Как это работает](#2-как-это-работает)
3. [Что взято готовым](#3-что-взято-готовым)
4. [Фильтр](#4-фильтр)
5. [Установка стенда](#5-установка-стенда)
6. [Часть 1: фильтр в Verilator](#6-часть-1-фильтр-в-verilator)
7. [Часть 2: фильтр в узле ROS 2](#7-часть-2-фильтр-в-узле-ros-2)
8. [Запуск и результаты](#8-запуск-и-результаты)
9. [Что может не получиться](#9-что-может-не-получиться)
10. [Источники](#10-источники)

## 1. Задача

Требования преподавателя:

- алгоритм управления роботом пишется на Verilog, как схема для ПЛИС;
- часть 1: алгоритм компилируется в Verilator, все файлы лежат в одной папке;
- часть 2: результат переносится в ROS 2 в Ubuntu (Lima) и работает там;
- время дискретное, реальный масштаб времени не нужен;
- результат это координаты робота по одометрии в консоли, по желанию CSV и график в matplotlib;
- робот берётся готовый, с описанием URDF и кинематикой.

Алгоритмом здесь выступает фильтр входного сигнала: робот должен трогаться плавно, без рывка.

## 2. Как это работает

Всё работает на MacBook (Apple M4): внутри Lima запущена Ubuntu 24.04, в ней ROS 2 Jazzy и симулятор Gazebo Harmonic.

```mermaid
flowchart LR
    drive["Узел turtlebot3_drive<br/>раз в 10 мс"] -- "0,3 м/с" --> model["Модель фильтра<br/>iiravg.v из Verilator"]
    model -- "плавная скорость" --> drive
    drive -- "/cmd_vel" --> bridge["Мост ros_gz_bridge"]
    bridge --> gz["Gazebo: Burger,<br/>плагин DiffDrive"]
    gz --> bridge
    bridge -- "/odom" --> echo["ros2 topic echo:<br/>консоль и CSV"]
```

По шагам:

1. Узел `turtlebot3_drive` от ROBOTIS раз в 10 мс подаёт заданную скорость 0,3 м/с на вход модели фильтра и делает один такт.
2. Выход фильтра узел отправляет роботу в топик `/cmd_vel` (топик в ROS 2 это именованный канал сообщений).
3. Мост `ros_gz_bridge` передаёт команду в Gazebo, плагин DiffDrive крутит колёса.
4. Тот же плагин считает одометрию, то есть положение и скорость робота по повороту колёс, и через мост отдаёт её в топик `/odom`.
5. Команда `ros2 topic echo /odom` печатает координаты в консоль или пишет их в CSV.

Робот едет прямо, потому что узел всегда отправляет угловую скорость 0, и тогда плагин крутит оба колеса одинаково ([формула в DiffDrive.cc, строки 633–637][gz-dd]).

## 3. Что взято готовым

| Часть | Откуда | Что меняется |
|---|---|---|
| Робот Burger, пустой мир, мост, файлы запуска | [ROBOTIS turtlebot3_simulations][tb-tree], ветка `jazzy`, коммит `45633014`, лицензия Apache 2.0 | одно слово в настройках моста |
| Узел `turtlebot3_drive` | там же, [`src/turtlebot3_drive.cpp`][tb-cpp] | 7 строк внутри одной функции и 1 слово в строке таймера |
| Фильтр `iiravg.v` | библиотека [ZipCPU dspfilters][zip-iiravg], лицензия LGPL v3, разбор в статье [«Two of the Simplest Digital filters»][zip-blog] | ничего, параметры задаются при компиляции |
| Тест фильтра | пример Verilator [`make_hello_c/sim_main.cpp`][vl-hello-main], лицензия CC0 | имя модели и цикл, около 12 строк |
| Сборка модели вместе с узлом | пример Verilator [`cmake_hello_c`][vl-hello-cmake], лицензия CC0 | 2 строки и одно слово в CMakeLists узла |
| Координаты и CSV | команда [`ros2 topic echo`][ros-echo] | без кода |
| График | пример [«Line plot»][mpl-line] из галереи matplotlib | скрипт на 12 строк |
| Порядок установки | [e-Manual ROBOTIS][em-sim], документация [ROS 2][ros-install], [Gazebo][gz-ros-install], [Lima][lima-docs] | |

Почему именно так:

- **Робот.** TurtleBot3 это учебный робот ROBOTIS с официальной симуляцией под ROS 2 Jazzy ([e-Manual, Simulation][em-sim]). У него уже есть описание URDF и кинематика, как требует задание.
- **Узел.** В `turtlebot3_drive` уже есть таймер на 10 мс ([строка 58][tb-timer]), отправка скорости `update_cmd_vel` ([строки 98–105][tb-updcmd]) и подписка на одометрию. Вместо своей программы достаточно заменить содержимое функции `update_callback` ([строки 110–162][tb-updcb]), где сейчас стоит объезд препятствий, и поменять одно слово в строке таймера (раздел 7.4).
- **Фильтр.** Формула ФНЧ первого порядка взята из Википедии ([Low-pass filter, Simple infinite impulse response filter][wiki-lpf]), а готовая схема на Verilog из библиотеки ZipCPU.

Данные робота:

| Параметр | Значение | Откуда |
|---|---|---|
| Расстояние между колёсами | 0,160 м | [model.sdf, строки 376–398][tb-sdf] |
| Радиус колеса | 0,033 м | там же |
| Предел ускорения в симуляции | 1,0 м/с² | там же |
| Частота одометрии | 50 Гц (в SDF написано 30, но не действует) | [model.sdf, строка 394][tb-sdf], [DiffDrive.cc, строка 323][gz-dd-odom] |
| Скорость, которую задаёт узел | 0,3 м/с | [turtlebot3_drive.hpp, строка 34][tb-hpp-lin] |
| Наибольшая скорость настоящего Burger | 0,22 м/с | [e-Manual, Features][em-features] |

Про частоту одометрии: в SDF у ROBOTIS параметр назван `odom_publisher_frequency`, а плагин читает `odom_publish_frequency` и по умолчанию берёт 50 Гц. Поэтому значение 30 не действует, и в CSV шаг 20 мс. На работу это не влияет, но в отчёте частоту правильно указывать 50 Гц.

Описаний робота два, оба в формате XML: URDF ([`turtlebot3_burger.urdf`][tb-urdf]) нужен ROS, а SDF ([`model.sdf`][tb-sdf]) нужен Gazebo, в нём та же геометрия плюс физика, датчики и плагин DiffDrive. Какие топики мост передаёт между ROS и Gazebo, записано в YAML ([`turtlebot3_burger_bridge.yaml`][tb-bridge]), а запуск описан в Python ([`empty_world.launch.py`][tb-empty]).

## 4. Фильтр

ФНЧ первого порядка сглаживает резкую ступеньку на входе в плавную кривую:

```text
y[i] = y[i-1] + α * (x[i] - y[i-1])
```

Здесь x это заданная скорость, y это скорость, которую получает робот. Если взять α = 1/64 = 1/2^6, умножение превращается в сдвиг на 6 разрядов, и схеме не нужен умножитель. Модуль [`iiravg.v`][zip-iiravg] делает ровно это:

- [строки 64–66][zip-core]: разность входа и выхода и её сдвиг, то есть умножение на α;
- [строки 68–72][zip-reg]: по фронту такта, если `i_ce = 1`, разность прибавляется к выходу.

Параметры задаются при компиляции ключами Verilator [`-G`][vl-opt-g], сам файл не правится:

| Параметр | Значение | Зачем |
|---|---|---|
| `IW` | 15 | ширина входа, скорость в мм/с помещается с запасом |
| `LGALPHA` | 6 | α = 1/64, фильтр отзывается примерно за 64 такта, это 0,64 с |
| `OW` | 21 | ширина выхода, 6 лишних разрядов под дробную часть |

Зачем дробная часть: сдвиг отбрасывает остаток, и с шириной по умолчанию (`OW = 16`, один дробный разряд) выход застрял бы примерно на 268 мм/с вместо 300. С шестью дробными разрядами выход доходит до 299,016 мм/с. Поэтому в узле выход делится на 64. Ключ [`--x-initial 0`][vl-opt-x] заставляет Verilator обнулить регистр на старте.

Расчёт ступеньки 300 мм/с по формуле модуля (это расчёт, не измерение, один такт 10 мс):

| Такт | Время | Выход, мм/с |
|---|---|---|
| 1 | 0,01 с | 4,688 |
| 64 | 0,64 с | 190,203 (63 %) |
| 193 | 1,93 с | 285,188 (95 %) |
| 399 и 400 | 3,99 с | 299,016 |

Без фильтра плагин DiffDrive разгоняет робота до 0,3 м/с примерно за 0,3 с, с фильтром до 95 % скорости примерно за 1,9 с. Разница должна быть хорошо видна на графике.

## 5. Установка стенда

Коротко порядок:

1. На маке поставить Lima и создать Ubuntu 24.04.
2. В Ubuntu поставить ROS 2 Jazzy, Gazebo, Verilator и Python-библиотеки.
3. Скачать и собрать симуляцию TurtleBot3.
4. Проверить, что робот едет по команде.
5. Часть 1: фильтр отдельно в Verilator.
6. Часть 2: фильтр внутри узла, сборка, два прогона, график.

### 5.1 Ubuntu в Lima (на маке)

```bash
brew install lima
limactl create --name=ros --cpus=6 --memory=8 template:ubuntu-24.04
limactl start ros
limactl shell ros
```

Машине отдаётся 6 ядер и 8 ГБ памяти. Домашняя папка мака видна в Ubuntu только для чтения ([настройка Lima по умолчанию][lima-mounts]), поэтому работа идёт в домашней папке Ubuntu, а готовые файлы забираются на мак командой [`limactl copy`][lima-copy].

### 5.2 ROS 2 Jazzy

Команды из [официальной инструкции][ros-install]:

```bash
sudo apt update && sudo apt install locales
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8

sudo apt install software-properties-common
sudo add-apt-repository universe

sudo apt update && sudo apt install curl -y
export ROS_APT_SOURCE_VERSION=$(curl -fsSL -o /dev/null -w '%{url_effective}' https://github.com/ros-infrastructure/ros-apt-source/releases/latest | awk -F/ '{print $NF}')
curl -L -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo ${UBUNTU_CODENAME:-${VERSION_CODENAME}})_all.deb"
sudo dpkg -i /tmp/ros2-apt-source.deb

sudo apt update && sudo apt upgrade
sudo apt install ros-jazzy-desktop ros-dev-tools
```

### 5.3 Gazebo, Verilator, Python

```bash
sudo apt install ros-jazzy-ros-gz verilator build-essential git python3-pandas python3-matplotlib xvfb
```

Gazebo Harmonic для Jazzy ставится одним пакетом `ros-jazzy-ros-gz` ([страница Gazebo][gz-ros-install]). Verilator в Ubuntu 24.04 версии 5.020 ([пакет][ubuntu-vl]). Ставить его нужно в Ubuntu, а не на мак: модель должна собираться той же версией Verilator, что и его библиотека.

### 5.4 Симуляция TurtleBot3

e-Manual клонирует четыре репозитория, но для симуляции нужен только `turtlebot3_simulations`. Остальные три нужны настоящему роботу, а единственная зависимость отсюда, `turtlebot3_msgs`, есть готовым пакетом, и её ставит [`rosdep`][ros-rosdep]. Коммит закреплён, чтобы номера строк совпадали со ссылками в этом README.

```bash
source /opt/ros/jazzy/setup.bash
mkdir -p ~/turtlebot3_ws/src
cd ~/turtlebot3_ws/src
git clone -b jazzy https://github.com/ROBOTIS-GIT/turtlebot3_simulations.git
git -C turtlebot3_simulations checkout 45633014a14e8f438495b532a723e4ad45cbbd31

cd ~/turtlebot3_ws
sudo rosdep init
rosdep update
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install

echo 'source /opt/ros/jazzy/setup.bash' >> ~/.bashrc
echo 'source ~/turtlebot3_ws/install/setup.bash' >> ~/.bashrc
echo 'export TURTLEBOT3_MODEL=burger' >> ~/.bashrc
source ~/.bashrc
```

### 5.5 Проверка стенда

Терминал 1, мир с роботом:

```bash
xvfb-run -a ros2 launch turtlebot3_gazebo empty_world.launch.py
```

В Lima нет экрана, поэтому мир запускается на виртуальном экране Xvfb (почему, см. [раздел 9](#9-что-может-не-получиться)). Без `xvfb-run` окно Gazebo падает, а сервер так и не начал публиковать `/odom` ([журнал](results/evidence/no_xvfb_world.log)).

Терминал 2 (новый `limactl shell ros`), координаты робота:

```bash
ros2 topic echo /odom --field pose.pose.position
```

Терминал 3, команда вперёд 0,1 м/с. Пока мост не исправлен, он ждёт сообщение `TwistStamped`:

```bash
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/TwistStamped "{twist: {linear: {x: 0.1}}}"
```

Если координата `x` во втором терминале растёт, стенд работает.

## 6. Часть 1: фильтр в Verilator

Все файлы части 1 лежат в одной папке `part1/`:

```bash
git clone https://github.com/StepNine/turtlebot3-mirea.git ~/turtlebot3-mirea
mkdir -p ~/turtlebot3-mirea/part1
cd ~/turtlebot3-mirea/part1
curl -O https://raw.githubusercontent.com/ZipCPU/dspfilters/16d7dc3b23af167759693da9caff7c7111805873/rtl/iiravg.v
cp /usr/share/verilator/examples/make_hello_c/sim_main.cpp .
```

В `sim_main.cpp` из примера Verilator нужно поменять имя модели и вместо пустого цикла подать ступеньку: 400 тактов по 300 мм/с, потом 400 тактов ноль. Каждый такт печатается строкой «номер такта, выход в мм/с». Правки относительно [исходного примера][vl-hello-main]:

```diff
 #include <verilated.h>
+#include <cstdio>

 // Include model header, generated from Verilating "top.v"
-#include "Vtop.h"
+#include "Viiravg.h"
@@
     // Construct the Verilated model, from Vtop.h generated from Verilating "top.v"
-    Vtop* top = new Vtop{contextp};
+    Viiravg* top = new Viiravg{contextp};

-    // Simulate until $finish
-    while (!contextp->gotFinish()) {
-
-        // Evaluate model
-        top->eval();
-    }
+    top->i_ce = 1;
+    for (int k = 1; k <= 800; k++) {
+        top->i_data = (k <= 400) ? 300 : 0;
+        top->i_clk = 0;
+        top->eval();
+        top->i_clk = 1;
+        top->eval();
+        printf("%d,%.3f\n", k, top->o_data / 64.0);
+    }
```

Компиляция и запуск ([описание ключей Verilator][vl-opts]: `--cc` вывод на C++, `--exe` собрать программу, `--build` сразу скомпилировать):

```bash
verilator --cc --exe --build -GLGALPHA=6 -GOW=21 --x-initial 0 iiravg.v sim_main.cpp
./obj_dir/Viiravg > step.csv
sed -n '1p;64p;193p;400p;799p' step.csv
```

В папке `obj_dir/` появляется модель на C++ и программа `Viiravg`. Строки 1, 64, 193 и 400 должны совпасть с таблицей из раздела 4, строка 799 должна быть нулевой.

## 7. Часть 2: фильтр в узле ROS 2

Все правки делаются в папке пакета:

```bash
cd ~/turtlebot3_ws/src/turtlebot3_simulations/turtlebot3_gazebo
mkdir hdl
cp ~/turtlebot3-mirea/part1/iiravg.v hdl/
```

### 7.1 Мост: одно слово

В ветке `jazzy` у ROBOTIS есть ошибка: узел отправляет сообщение `Twist` ([строка 42][tb-pub]), а мост ждёт `TwistStamped` ([строка 32][tb-bridge-cmd]). В ROS 2 сообщения доходят, только если тип совпадает, поэтому исходный узел робота не двигает. В комментарии к строке 32 сами авторы пишут, что для `Twist` тип надо поменять. Так и делается, в `params/turtlebot3_burger_bridge.yaml`:

```diff
-  ros_type_name: "geometry_msgs/msg/TwistStamped" # If you use Twist, you need to change the type to Twist
+  ros_type_name: "geometry_msgs/msg/Twist" # If you use Twist, you need to change the type to Twist
```

Открытый [pull request #262][tb-pr262] эту ошибку до конца не исправляет: в его версии узел всё ещё создаёт издателя типа `Twist` ([строка 44][tb-pr262-ctor]).

### 7.2 CMakeLists.txt: одно слово и две строки

Две новые строки взяты из [примера cmake_hello_c][vl-hello-cmake]: `find_package` находит Verilator, `verilate()` при сборке переводит `iiravg.v` в C++ и добавляет модель в программу узла. Слово `PUBLIC` нужно потому, что `verilate()` подключает библиотеки вызовом `target_link_libraries(... PUBLIC ...)` ([строки 337–343][vl-cfg-link]), а CMake запрещает для одной программы смешивать записи с `PUBLIC` и без него (правило [CMP0023][cmake-cmp0023]).

```diff
 add_executable(${EXEC_NAME} src/turtlebot3_drive.cpp)
-target_link_libraries(${EXEC_NAME}
+target_link_libraries(${EXEC_NAME} PUBLIC
   ${geometry_msgs_TARGETS}
   ${nav_msgs_TARGETS}
   ${sensor_msgs_TARGETS}
   rclcpp::rclcpp
   tf2::tf2
 )
+find_package(verilator REQUIRED HINTS $ENV{VERILATOR_ROOT})
+verilate(${EXEC_NAME} SOURCES hdl/iiravg.v VERILATOR_ARGS -GLGALPHA=6 -GOW=21 --x-initial 0)
```

### 7.3 turtlebot3_drive.hpp: две строки

Подключить модель и добавить её в класс узла ([строки 20–25][tb-hpp-inc] и [50–62][tb-hpp-members]):

```diff
 #include <tf2/LinearMath/Quaternion.hpp>
+#include "Viiravg.h"
@@
   rclcpp::TimerBase::SharedPtr update_timer_;
+  Viiravg filter_;
```

### 7.4 turtlebot3_drive.cpp: тело одной функции

Содержимое `update_callback` ([строки 110–162][tb-updcb], объезд препятствий) заменяется. Обращение к модели повторяет пример Verilator: выставить входы, такт 0, `eval()`, такт 1, `eval()`, прочитать выход. Отправка скорости остаётся штатной, через `update_cmd_vel`.

```cpp
void Turtlebot3Drive::update_callback()
{
  filter_.i_ce = 1;
  filter_.i_data = LINEAR_VELOCITY * 1000;
  filter_.i_clk = 0;
  filter_.eval();
  filter_.i_clk = 1;
  filter_.eval();
  update_cmd_vel(filter_.o_data / 64000.0, 0.0);
}
```

Ещё одно слово в [строке 58][tb-timer]: `create_wall_timer` заменяется на `create_timer`, а узел запускается с параметром `use_sim_time:=true`.

```diff
-  update_timer_ = this->create_wall_timer(10ms, std::bind(&Turtlebot3Drive::update_callback, this));
+  update_timer_ = this->create_timer(10ms, std::bind(&Turtlebot3Drive::update_callback, this));
```

Без этого таймер идёт по часам компьютера ([прогон со старым таймером](results/evidence/odom_filter_walltimer.csv): скорость 0,284 м/с уже через 0,32 с после начала движения, а с таймером по времени симуляции в тот же момент было 0,124), а симуляция в Lima без видеокарты работает медленнее реального времени (на стенде от 0,19 до 1,8 от реального, по `real_time_factor` из `/stats`). Фильтр тогда успевал сделать сотни тактов за доли секунды симуляции, и разгон с фильтром почти не отличался от разгона без него. `create_timer` по описанию в `rclcpp/node.hpp` создаёт таймер по часам узла, а с `use_sim_time:=true` часы узла это время симуляции из топика `/clock`. Теперь один такт фильтра это ровно 10 мс времени симуляции, это и есть дискретное время.

### 7.5 Сборка и сохранение правок

```bash
cd ~/turtlebot3_ws
colcon build --symlink-install --packages-select turtlebot3_gazebo
source install/setup.bash

mkdir -p ~/turtlebot3-mirea/part2
git -C src/turtlebot3_simulations add -N turtlebot3_gazebo/hdl/iiravg.v
git -C src/turtlebot3_simulations diff > ~/turtlebot3-mirea/part2/turtlebot3_gazebo.patch
```

Патч хранит все правки части 2 в одном файле, на чистой копии ROBOTIS они повторяются командой `git apply`.

### Сколько своего кода

| Где | Что своё |
|---|---|
| `iiravg.v` | ничего |
| `part1/sim_main.cpp` | около 12 строк: имя модели и цикл со ступенькой |
| `turtlebot3_burger_bridge.yaml` | 1 слово |
| `CMakeLists.txt` | 1 слово и 2 строки |
| `turtlebot3_drive.hpp` | 2 строки |
| `turtlebot3_drive.cpp` | 7 строк и 1 слово |
| `scripts/plot_odom.py` | 12 строк по примеру matplotlib |

## 8. Запуск и результаты

Делается два прогона с одинаковым стартом.

**Без фильтра.** Терминал 1: `xvfb-run -a ros2 launch turtlebot3_gazebo empty_world.launch.py`. Терминал 2, запись одометрии:

```bash
ros2 topic echo /odom --csv --no-arr > ~/turtlebot3-mirea/odom_raw.csv
```

Терминал 3, сразу 0,3 м/с (после правки моста отправляется `Twist`):

```bash
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.3}}"
```

Через 5–6 секунд всё останавливается через Ctrl+C.

**С фильтром.** Терминал 1 снова мир. Терминал 2:

```bash
ros2 topic echo /odom --csv --no-arr > ~/turtlebot3-mirea/odom_filter.csv
```

Терминал 3:

```bash
ros2 run turtlebot3_gazebo turtlebot3_drive --ros-args -p use_sim_time:=true
```

Координаты в консоли во время любого прогона: `ros2 topic echo /odom --field pose.pose.position` (пример из [справки самой команды][ros-echo-field]).

В CSV поля идут в порядке сообщения [Odometry][ros-odom]: столбцы 0 и 1 это время, 4 и 5 это координаты x и y, 12 это скорость вперёд. Ключ `--no-arr` заменяет массивы ковариаций одним столбцом-меткой ([convert.py][ros-csv-code]).

**График.** `scripts/plot_odom.py`, по [примеру «Line plot»][mpl-line] из галереи matplotlib, CSV читается через [pandas.read_csv][pd-read]:

```python
import sys
import matplotlib.pyplot as plt
import pandas as pd

fig, ax = plt.subplots()
for name in sys.argv[1:]:
    d = pd.read_csv(name, header=None)
    t = d[0] + d[1] / 1e9
    ax.plot(t - t[0], d[12], label=name)
ax.set(xlabel='время, с', ylabel='скорость, м/с', title='Разгон TurtleBot3')
ax.grid()
ax.legend()
fig.savefig('speed.png')
```

```bash
cd ~/turtlebot3-mirea
python3 scripts/plot_odom.py odom_raw.csv odom_filter.csv
```

На маке картинка забирается так: `limactl copy ros:~/turtlebot3-mirea/speed.png .`

Время на графике идёт от начала записи, поэтому кривые могут быть сдвинуты. Сравнивается форма: без фильтра почти излом, с фильтром плавная кривая.

### Результаты

Стенд: MacBook (Apple M4), Lima 2.3.0, Ubuntu 24.04.5 (arm64), ROS 2 Jazzy, Gazebo Harmonic, Verilator 5.020. Сборка `turtlebot3_gazebo` с моделью фильтра занимает 6–8 с. Версии: [`results/evidence/env.txt`](results/evidence/env.txt).

**Часть 1.** Вывод `./obj_dir/Viiravg` ([`results/step.csv`](results/step.csv)) совпал с расчётом из раздела 4 во всех контрольных строках:

```text
1,4.688
64,190.203
193,285.188
400,299.016
799,0.000
```

**Проверка стенда до правок** ([`results/check_before_patch.txt`](results/check_before_patch.txt)). `/odom` появился через 6 с после запуска мира, по команде `TwistStamped` 0,1 м/с робот проехал 0,55 м за 6 с. Ошибка типов подтвердилась: у исходного узла `turtlebot3_drive` в `/cmd_vel` тип `Twist`, а мост подписан на `TwistStamped`.

**Часть 2.** Скорость робота по одометрии с фильтром, время от начала движения ([`results/odom_filter.csv`](results/odom_filter.csv)):

| Время замера | Расчёт на том же такте, м/с | Одометрия, м/с |
|---|---|---|
| 0,64 с | 0,190 | 0,193 |
| 1,48 с | 0,270 | 0,271 |
| 1,94 с | 0,285 | 0,286 |
| 4,02 с | 0,299 | 0,299 |

Одометрия приходит раз в 20 мс, поэтому в таблице ближайшие замеры. Расчёт взят на том же такте фильтра (такт 10 мс).

Без фильтра ([`results/odom_raw.csv`](results/odom_raw.csv)) робот разгоняется до 0,2999 м/с за 0,30 с и до 0,3000 м/с за 0,32 с, это предел ускорения плагина DiffDrive 1 м/с². Робот едет прямо: координата `y` в конце обоих прогонов порядка 1e-11 м. Первые строки координат из консоли: [`results/filter_positions.txt`](results/filter_positions.txt).

![Скорость робота без фильтра и с фильтром](results/speed.png)

![Gazebo: TurtleBot3 Burger в пустом мире, узел с фильтром](results/gazebo.png)

Снимок окна Gazebo снят на виртуальном экране Xvfb командой `import -window root` (ImageMagick), камера подведена к роботу сервисом окна Gazebo `/gui/move_to` (ответ `data: true`, [`results/evidence/screenshot_move_to.txt`](results/evidence/screenshot_move_to.txt)).

## 9. Что может не получиться

- **Gazebo без экрана.** У лидара Burger тип `gpu_lidar`, ему нужна графика, а в Lima нет X-сервера. По [документации Gazebo][gz-headless] без X-сервера нужен ключ `--headless-rendering`, а файл запуска ROBOTIS его не передаёт ([строка 47][tb-empty]). На стенде без `xvfb-run` окно Gazebo упало с ошибкой Qt `could not connect to display`, а `/odom` не появился ([журнал](results/evidence/no_xvfb_world.log)). С `xvfb-run` мир поднимается за 6 с, поэтому все команды запуска мира в этом README идут через него.
- **Время.** Таймер по часам компьютера давал неверный результат при медленной симуляции, поэтому в узле `create_timer` и `use_sim_time:=true` (раздел 7.4).
- **Скорость.** Узел задаёт 0,3 м/с, у настоящего Burger предел 0,22 м/с. Если нужно как у настоящего, меняется одно число в [строке 34 .hpp][tb-hpp-lin].

## 10. Источники

ROBOTIS, TurtleBot3:

1. turtlebot3_simulations, ветка jazzy, коммит 45633014 (27.06.2025): https://github.com/ROBOTIS-GIT/turtlebot3_simulations/tree/45633014a14e8f438495b532a723e4ad45cbbd31
2. TurtleBot3 e-Manual, Quick Start: https://emanual.robotis.com/docs/en/platform/turtlebot3/quick-start/
3. TurtleBot3 e-Manual, Simulation: https://emanual.robotis.com/docs/en/platform/turtlebot3/simulation/
4. TurtleBot3 e-Manual, Features: https://emanual.robotis.com/docs/en/platform/turtlebot3/features/
5. Pull request #262 «Changed turtlebot3_drive.cpp to use TwistStamped»: https://github.com/ROBOTIS-GIT/turtlebot3_simulations/pull/262

Фильтр:

6. ZipCPU dspfilters, rtl/iiravg.v, коммит 16d7dc3: https://github.com/ZipCPU/dspfilters/blob/16d7dc3b23af167759693da9caff7c7111805873/rtl/iiravg.v
7. D. Gisselquist. Two of the Simplest Digital filters, ZipCPU, 19.08.2017: https://zipcpu.com/dsp/2017/08/19/simple-filter.html
8. Low-pass filter, Simple infinite impulse response filter, Wikipedia: https://en.wikipedia.org/wiki/Low-pass_filter#Simple_infinite_impulse_response_filter
9. Экспоненциальное сглаживание, Википедия: https://ru.wikipedia.org/wiki/Экспоненциальное_сглаживание

Verilator и CMake:

10. Verilator 5.020, пример make_hello_c/sim_main.cpp: https://github.com/verilator/verilator/blob/v5.020/examples/make_hello_c/sim_main.cpp
11. Verilator 5.020, пример cmake_hello_c/CMakeLists.txt: https://github.com/verilator/verilator/blob/v5.020/examples/cmake_hello_c/CMakeLists.txt
12. Verilator 5.020, verilator-config.cmake.in, функция verilate(): https://github.com/verilator/verilator/blob/v5.020/verilator-config.cmake.in
13. Verilator 5.020, описание ключей командной строки: https://github.com/verilator/verilator/blob/v5.020/docs/guide/exe_verilator.rst
14. Пакет verilator в Ubuntu 24.04: https://packages.ubuntu.com/noble/verilator
15. CMake, политика CMP0023: https://cmake.org/cmake/help/latest/policy/CMP0023.html

ROS 2 и Gazebo:

16. ROS 2 Jazzy, установка на Ubuntu: https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html
17. ROS 2 Jazzy, учебник по rosdep: https://docs.ros.org/en/jazzy/Tutorials/Intermediate/Rosdep.html
18. Gazebo, установка вместе с ROS: https://gazebosim.org/docs/all/ros_installation
19. Gazebo, Headless rendering: https://gazebosim.org/api/sim/8/headless_rendering.html
20. gz-sim, плагин DiffDrive: https://github.com/gazebosim/gz-sim/blob/5db0607bbd5f811699360c22f255703e0642a344/src/systems/diff_drive/DiffDrive.cc
21. ros2cli, ros2 topic echo: https://github.com/ros2/ros2cli/blob/0b0bef7982613a1ef14f2aa260829df88bd9cdb6/ros2topic/ros2topic/verb/echo.py
22. rosidl_runtime_py, message_to_csv: https://github.com/ros2/rosidl_runtime_py/blob/jazzy/rosidl_runtime_py/convert.py
23. nav_msgs/Odometry: https://github.com/ros2/common_interfaces/blob/jazzy/nav_msgs/msg/Odometry.msg

Lima и Python:

24. Lima, документация: https://lima-vm.io/docs/
25. Lima, limactl copy: https://lima-vm.io/docs/reference/limactl_copy/
26. matplotlib, Line plot: https://matplotlib.org/stable/gallery/lines_bars_and_markers/simple_plot.html
27. pandas.read_csv: https://pandas.pydata.org/docs/reference/api/pandas.read_csv.html

[tb-tree]: https://github.com/ROBOTIS-GIT/turtlebot3_simulations/tree/45633014a14e8f438495b532a723e4ad45cbbd31
[tb-cpp]: https://github.com/ROBOTIS-GIT/turtlebot3_simulations/blob/45633014a14e8f438495b532a723e4ad45cbbd31/turtlebot3_gazebo/src/turtlebot3_drive.cpp
[tb-pub]: https://github.com/ROBOTIS-GIT/turtlebot3_simulations/blob/45633014a14e8f438495b532a723e4ad45cbbd31/turtlebot3_gazebo/src/turtlebot3_drive.cpp#L42
[tb-timer]: https://github.com/ROBOTIS-GIT/turtlebot3_simulations/blob/45633014a14e8f438495b532a723e4ad45cbbd31/turtlebot3_gazebo/src/turtlebot3_drive.cpp#L58
[tb-updcmd]: https://github.com/ROBOTIS-GIT/turtlebot3_simulations/blob/45633014a14e8f438495b532a723e4ad45cbbd31/turtlebot3_gazebo/src/turtlebot3_drive.cpp#L98-L105
[tb-updcb]: https://github.com/ROBOTIS-GIT/turtlebot3_simulations/blob/45633014a14e8f438495b532a723e4ad45cbbd31/turtlebot3_gazebo/src/turtlebot3_drive.cpp#L110-L162
[tb-hpp-inc]: https://github.com/ROBOTIS-GIT/turtlebot3_simulations/blob/45633014a14e8f438495b532a723e4ad45cbbd31/turtlebot3_gazebo/include/turtlebot3_gazebo/turtlebot3_drive.hpp#L20-L25
[tb-hpp-lin]: https://github.com/ROBOTIS-GIT/turtlebot3_simulations/blob/45633014a14e8f438495b532a723e4ad45cbbd31/turtlebot3_gazebo/include/turtlebot3_gazebo/turtlebot3_drive.hpp#L34
[tb-hpp-members]: https://github.com/ROBOTIS-GIT/turtlebot3_simulations/blob/45633014a14e8f438495b532a723e4ad45cbbd31/turtlebot3_gazebo/include/turtlebot3_gazebo/turtlebot3_drive.hpp#L50-L62
[tb-bridge]: https://github.com/ROBOTIS-GIT/turtlebot3_simulations/blob/45633014a14e8f438495b532a723e4ad45cbbd31/turtlebot3_gazebo/params/turtlebot3_burger_bridge.yaml
[tb-bridge-cmd]: https://github.com/ROBOTIS-GIT/turtlebot3_simulations/blob/45633014a14e8f438495b532a723e4ad45cbbd31/turtlebot3_gazebo/params/turtlebot3_burger_bridge.yaml#L30-L34
[tb-sdf]: https://github.com/ROBOTIS-GIT/turtlebot3_simulations/blob/45633014a14e8f438495b532a723e4ad45cbbd31/turtlebot3_gazebo/models/turtlebot3_burger/model.sdf#L376-L398
[tb-urdf]: https://github.com/ROBOTIS-GIT/turtlebot3_simulations/blob/45633014a14e8f438495b532a723e4ad45cbbd31/turtlebot3_gazebo/urdf/turtlebot3_burger.urdf
[tb-empty]: https://github.com/ROBOTIS-GIT/turtlebot3_simulations/blob/45633014a14e8f438495b532a723e4ad45cbbd31/turtlebot3_gazebo/launch/empty_world.launch.py#L43-L55
[tb-pr262]: https://github.com/ROBOTIS-GIT/turtlebot3_simulations/pull/262
[tb-pr262-ctor]: https://github.com/UoY-RoboStar/turtlebot3_simulations/blob/148882bea1df18ecc113f51d8daafabac38d6ba0/turtlebot3_gazebo/src/turtlebot3_drive.cpp#L44
[em-sim]: https://emanual.robotis.com/docs/en/platform/turtlebot3/simulation/
[em-features]: https://emanual.robotis.com/docs/en/platform/turtlebot3/features/
[gz-dd]: https://github.com/gazebosim/gz-sim/blob/5db0607bbd5f811699360c22f255703e0642a344/src/systems/diff_drive/DiffDrive.cc#L633-L637
[gz-dd-odom]: https://github.com/gazebosim/gz-sim/blob/5db0607bbd5f811699360c22f255703e0642a344/src/systems/diff_drive/DiffDrive.cc#L323
[gz-headless]: https://gazebosim.org/api/sim/8/headless_rendering.html
[zip-iiravg]: https://github.com/ZipCPU/dspfilters/blob/16d7dc3b23af167759693da9caff7c7111805873/rtl/iiravg.v
[zip-core]: https://github.com/ZipCPU/dspfilters/blob/16d7dc3b23af167759693da9caff7c7111805873/rtl/iiravg.v#L64-L66
[zip-reg]: https://github.com/ZipCPU/dspfilters/blob/16d7dc3b23af167759693da9caff7c7111805873/rtl/iiravg.v#L68-L72
[zip-blog]: https://zipcpu.com/dsp/2017/08/19/simple-filter.html
[wiki-lpf]: https://en.wikipedia.org/wiki/Low-pass_filter#Simple_infinite_impulse_response_filter
[vl-hello-main]: https://github.com/verilator/verilator/blob/v5.020/examples/make_hello_c/sim_main.cpp
[vl-hello-cmake]: https://github.com/verilator/verilator/blob/v5.020/examples/cmake_hello_c/CMakeLists.txt#L26-L37
[vl-cfg-link]: https://github.com/verilator/verilator/blob/v5.020/verilator-config.cmake.in#L337-L343
[vl-opts]: https://github.com/verilator/verilator/blob/v5.020/docs/guide/exe_verilator.rst
[vl-opt-g]: https://github.com/verilator/verilator/blob/v5.020/docs/guide/exe_verilator.rst#L590-L599
[vl-opt-x]: https://github.com/verilator/verilator/blob/v5.020/docs/guide/exe_verilator.rst#L1637-L1652
[ubuntu-vl]: https://packages.ubuntu.com/noble/verilator
[cmake-cmp0023]: https://cmake.org/cmake/help/latest/policy/CMP0023.html
[ros-install]: https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html
[ros-rosdep]: https://docs.ros.org/en/jazzy/Tutorials/Intermediate/Rosdep.html
[gz-ros-install]: https://gazebosim.org/docs/all/ros_installation
[ros-echo]: https://github.com/ros2/ros2cli/blob/0b0bef7982613a1ef14f2aa260829df88bd9cdb6/ros2topic/ros2topic/verb/echo.py#L62-L90
[ros-echo-field]: https://github.com/ros2/ros2cli/blob/0b0bef7982613a1ef14f2aa260829df88bd9cdb6/ros2topic/ros2topic/verb/echo.py#L72-L76
[ros-csv-code]: https://github.com/ros2/rosidl_runtime_py/blob/jazzy/rosidl_runtime_py/convert.py#L101-L159
[ros-odom]: https://github.com/ros2/common_interfaces/blob/jazzy/nav_msgs/msg/Odometry.msg
[lima-docs]: https://lima-vm.io/docs/
[lima-mounts]: https://github.com/lima-vm/lima/blob/v2.3.0/templates/_default/mounts.yaml
[lima-copy]: https://lima-vm.io/docs/reference/limactl_copy/
[mpl-line]: https://matplotlib.org/stable/gallery/lines_bars_and_markers/simple_plot.html
[pd-read]: https://pandas.pydata.org/docs/reference/api/pandas.read_csv.html
