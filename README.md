# turtlebot3-mirea

Учебный проект, РТУ МИРЭА. Робот TurtleBot3 Burger в симуляторе Gazebo едет прямо и плавно разгоняется. Команда скорости перед отправкой роботу проходит через фильтр нижних частот первого порядка, описанный на Verilog. Verilator переводит фильтр в модель на C++, и эта модель работает внутри готового узла ROS 2.

Проект собран из готовых частей. Робот, мир, мост и узел управления взяты у ROBOTIS, фильтр взят из открытой библиотеки ZipCPU, обвязка модели взята из примеров Verilator. Свой код сведён к точечным правкам, каждая правка ниже показана построчно и со ссылкой на место, откуда она взята.

> **Статус на 02.12.2026.** README описывает план работы и команды. Стенд ещё не собран, поэтому раздел [Результаты](#12-результаты) пока пустой. Команды взяты из официальной документации, на стенде они будут проверяться по шагам, а этот файл будет дополняться.

## Содержание

1. [Задача](#1-задача)
2. [Как устроена работа](#2-как-устроена-работа)
3. [Что взято готовым](#3-что-взято-готовым)
4. [Как нашлись эти части](#4-как-нашлись-эти-части)
5. [Робот TurtleBot3 Burger и его файлы](#5-робот-turtlebot3-burger-и-его-файлы)
6. [Как проходит сигнал](#6-как-проходит-сигнал)
7. [Фильтр](#7-фильтр)
8. [Стенд: Lima, Ubuntu, ROS 2, Gazebo, TurtleBot3](#8-стенд-lima-ubuntu-ros-2-gazebo-turtlebot3)
9. [Часть 1: фильтр в Verilator](#9-часть-1-фильтр-в-verilator)
10. [Часть 2: фильтр внутри узла turtlebot3_drive](#10-часть-2-фильтр-внутри-узла-turtlebot3_drive)
11. [Запуск и запись одометрии](#11-запуск-и-запись-одометрии)
12. [Результаты](#12-результаты)
13. [Итоговый порядок действий](#13-итоговый-порядок-действий)
14. [Сколько своего кода](#14-сколько-своего-кода)
15. [Что может пойти не так](#15-что-может-пойти-не-так)
16. [Источники](#16-источники)

## 1. Задача

Требования преподавателя:

- алгоритм управления роботом реализуется как схема для ПЛИС на Verilog;
- работа делится на две части. Первая: алгоритм создаётся и компилируется в Verilator, файлы при этом лежат в одной папке. Вторая: результат переносится в ROS 2 внутри Ubuntu (Lima) и используется там;
- реальный масштаб времени не нужен, модель работает по шагам (дискретное время);
- визуализация не обязательна. Результат это координаты робота по одометрии в консоли. По желанию значения выгружаются в файл, и по ним строится график в matplotlib;
- робот берётся готовый, с описанием URDF и кинематикой.

В этой работе алгоритмом выступает фильтр входного сигнала. Робот должен ехать прямо, а скорость должна нарастать плавно, без рывка на старте.

## 2. Как устроена работа

Платформа: MacBook на Apple M4 (10 ядер, 16 ГБ), в нём Lima с Ubuntu 24.04, в Ubuntu ROS 2 Jazzy и Gazebo Harmonic, в Gazebo робот TurtleBot3 Burger.

```mermaid
flowchart LR
    subgraph mac["MacBook, macOS"]
        subgraph lima["Lima: Ubuntu 24.04"]
            subgraph ros["ROS 2 Jazzy"]
                drive["turtlebot3_drive (ROBOTIS)<br/>таймер 10 мс"]
                model["модель iiravg.v<br/>собрана Verilator"]
                bridge["ros_gz_bridge"]
                echo["ros2 topic echo /odom<br/>консоль и CSV"]
            end
            gz["Gazebo Harmonic<br/>TurtleBot3 Burger, плагин DiffDrive"]
        end
    end
    drive -- "0,3 м/с в мм/с, один такт" --> model
    model -- "отфильтрованная скорость" --> drive
    drive -- "/cmd_vel" --> bridge
    bridge -- "cmd_vel" --> gz
    gz -- "odom" --> bridge
    bridge -- "/odom" --> echo
```

- **Часть 1, модель «процессора».** Готовый модуль фильтра `iiravg.v` компилируется Verilator в C++ модель. Готовый пример Verilator с небольшой правкой подаёт на вход ступеньку и печатает выход по тактам. Всё лежит в папке `part1/`, результат компиляции в `part1/obj_dir/`.
- **Часть 2, среда.** Тот же `iiravg.v` подключается к готовому узлу `turtlebot3_drive`. Каждое срабатывание таймера узла (раз в 10 мс) это один такт фильтра, то есть время дискретное. Выход фильтра уходит роботу через топик `/cmd_vel`, координаты снимаются с топика `/odom`.

## 3. Что взято готовым

| Что | Откуда | Лицензия | Как используется |
|---|---|---|---|
| Робот Burger, пустой мир, мост, файлы запуска | [ROBOTIS turtlebot3_simulations][tb-tree], ветка `jazzy`, коммит `45633014` | [Apache 2.0][tb-license] | без изменений, кроме одного слова в настройках моста |
| Узел `turtlebot3_drive` | тот же репозиторий, [`turtlebot3_drive.cpp`][tb-cpp] | Apache 2.0 | меняется тело одной функции `update_callback` |
| Порядок установки | [ROBOTIS e-Manual, Quick Start][em-quick] и [Simulation][em-sim] | | команды установки и запуска |
| Фильтр `iiravg.v` | [ZipCPU dspfilters][zip-iiravg], коммит `16d7dc3`, автор Dan Gisselquist | LGPL v3, [строки 14–35 файла][zip-license] | файл без изменений, параметры задаются при сборке |
| Обвязка модели на C++ | Verilator 5.020, пример [`make_hello_c/sim_main.cpp`][vl-hello-main] | CC0 | основа теста в части 1 |
| Сборка модели в CMake | Verilator 5.020, пример [`cmake_hello_c`][vl-hello-cmake], функция `verilate()` | CC0 | две строки в CMakeLists узла |
| ROS 2 Jazzy | [docs.ros.org][ros-install] | Apache 2.0 | обмен сообщениями, сборка colcon |
| Gazebo Harmonic и ros_gz | [gazebosim.org][gz-ros-install] | Apache 2.0 | физика, привод, одометрия |
| Lima | [lima-vm.io][lima-docs] | Apache 2.0 | Ubuntu на маке |
| Вывод координат и CSV | [`ros2 topic echo`][ros-echo] | Apache 2.0 | без своего кода |
| График | [пример «Line plot» из галереи matplotlib][mpl-line] и [pandas.read_csv][pd-read] | | скрипт на 12 строк |

Ссылки на ROBOTIS, ZipCPU и Verilator ведут на конкретный коммит или тег, а не на ветку. Так номера строк не съедут, если авторы что-то поменяют.

## 4. Как нашлись эти части

**Робот.** По заданию нужен готовый робот с URDF и кинематикой. TurtleBot3 это учебный робот ROBOTIS, у него есть официальная симуляция под ROS 2 Jazzy. Она описана в e-Manual в разделе [Simulation][em-sim], там же дана ссылка на репозиторий `turtlebot3_simulations`.

**Узел.** В e-Manual на вкладке Humble раздела Simulation есть команда `ros2 run turtlebot3_gazebo turtlebot3_drive`, она запускает объезд препятствий. На вкладке Jazzy этой команды нет, но сам узел в ветке `jazzy` есть, он собирается в [CMakeLists.txt, строки 51–60][tb-cmake-drive]. В узле уже есть всё нужное: таймер на 10 мс ([строка 58][tb-timer]), функция отправки скорости `update_cmd_vel` ([строки 98–105][tb-updcmd]) и подписка на одометрию. Поэтому своя программа не нужна, достаточно заменить содержимое функции `update_callback` ([строки 110–162][tb-updcb]), где сейчас автомат объезда.

**Фильтр.** Формула ФНЧ первого порядка в дискретном времени есть в Википедии, раздел [Simple infinite impulse response filter][wiki-lpf] статьи «Low-pass filter». Готовая реализация на Verilog нашлась в открытой библиотеке фильтров ZipCPU. Автор разбирает её в статье блога [«Two of the Simplest Digital filters»][zip-blog] (19.08.2017), а исходник лежит в репозитории [dspfilters][zip-iiravg].

**Обвязка модели.** Verilator в Ubuntu ставится вместе с примерами, они попадают в `/usr/share/verilator/examples/` ([список файлов пакета][ubuntu-vl-files]). Пример `make_hello_c` показывает, как создать модель и вызывать `eval()`. Пример `cmake_hello_c` показывает, как собрать модель через CMake функцией `verilate()`.

**Несовместимость типов.** При сравнении узла и настроек моста нашлась ошибка в самой ветке `jazzy`. Узел отправляет `geometry_msgs/msg/Twist` ([строка 42][tb-pub]), а мост ждёт `geometry_msgs/msg/TwistStamped` ([строка 32][tb-bridge-cmd]). В ROS 2 издатель и подписчик соединяются, только если совпадает и имя топика, и тип сообщения, так что команды исходного узла до Gazebo не доходят. В комментарии той же строки 32 написано: «If you use Twist, you need to change the type to Twist». Так и делается, меняется одно слово. Открытый [pull request #262][tb-pr262] эту ошибку целиком не закрывает: в его версии конструктор всё ещё создаёт издателя типа `Twist` ([строка 44][tb-pr262-ctor]).

**Правило CMake.** Функция `verilate()` подключает библиотеки вызовом `target_link_libraries(... PUBLIC ...)` ([verilator-config.cmake.in, строки 337–343][vl-cfg-link]). В CMakeLists узла ROBOTIS тот же вызов записан без слова `PUBLIC` ([строка 54][tb-cmake-drive]). CMake запрещает смешивать эти две формы записи для одной цели, это правило [CMP0023][cmake-cmp0023]. Поэтому в строку 54 добавляется слово `PUBLIC`.

## 5. Робот TurtleBot3 Burger и его файлы

Описаний робота два, оба в формате XML:

- **URDF** ([`urdf/turtlebot3_burger.urdf`][tb-urdf]) нужен ROS. В нём звенья `base_footprint`, `base_link`, колёса, опорный шарик, IMU и лидар, и шарниры между ними. Колёса висят на шарнирах типа `continuous` в точках y = +0,08 м и y = −0,08 м;
- **SDF** ([`models/turtlebot3_burger/model.sdf`][tb-sdf]) нужен Gazebo. Там та же геометрия плюс физика, датчики и плагины. Кинематику задаёт плагин DiffDrive в [строках 376–398][tb-sdf].

Остальные файлы стенда:

| Файл | Формат | Что делает |
|---|---|---|
| [`launch/empty_world.launch.py`][tb-empty] | Python | запускает сервер Gazebo с пустым миром (ключи `-r -s`, строка 47), окно Gazebo (ключ `-g`, строка 54) и появление робота |
| [`launch/spawn_turtlebot3.launch.py`][tb-spawn] | Python | ставит `model.sdf` в мир и запускает мост с настройками из YAML |
| [`params/turtlebot3_burger_bridge.yaml`][tb-bridge] | YAML | какие топики мост переносит между ROS и Gazebo и с какими типами |
| [`worlds/empty_world.world`][tb-world] | SDF | пустой мир |
| [`package.xml`][tb-package] | XML | имя пакета, версия 2.3.7, зависимости |

Параметры робота:

| Параметр | Значение | Источник |
|---|---|---|
| Расстояние между колёсами L, `wheel_separation` | 0,160 м | [model.sdf, строки 376–398][tb-sdf] |
| Радиус колеса r, `wheel_radius` | 0,033 м | там же |
| Предел линейного ускорения, `max_linear_acceleration` | 1,0 м/с² | там же |
| Частота одометрии | 30 Гц | там же |
| Лидар | 360 лучей, от 0,12 до 3,5 м, 5 Гц | [model.sdf, строки 135–160][tb-lidar] |
| Наибольшая линейная скорость настоящего Burger | 0,22 м/с | [e-Manual, Features][em-features] |
| Наибольшая угловая скорость | 2,84 рад/с | там же |
| Размеры и масса | 138 × 178 × 192 мм, 1 кг | там же |
| Скорость, которую задаёт узел, `LINEAR_VELOCITY` | 0,3 м/с | [turtlebot3_drive.hpp, строка 34][tb-hpp-lin] |

Скорости колёс плагин DiffDrive считает по командам v (линейная) и ω (угловая) ([DiffDrive.cc, строки 633–637][gz-dd]):

```text
скорость правого колеса = (v + ω * L / 2) / r
скорость левого колеса  = (v - ω * L / 2) / r
```

После правки узел всегда отправляет ω = 0, поэтому оба колеса крутятся одинаково, 0,3 / 0,033 ≈ 9,1 рад/с, и робот едет прямо. Одометрию считает тот же плагин: по повороту колёс он накапливает положение робота и 30 раз в секунду отправляет его в топик `odom`.

## 6. Как проходит сигнал

| Топик | Тип в ROS 2 | Кто отправляет | Кто читает |
|---|---|---|---|
| `/cmd_vel` | `geometry_msgs/msg/Twist` (после правки моста) | `turtlebot3_drive` | мост, дальше DiffDrive в Gazebo |
| `/odom` | `nav_msgs/msg/Odometry` | DiffDrive через мост | `turtlebot3_drive`, `ros2 topic echo` |
| `/scan` | `sensor_msgs/msg/LaserScan` | лидар через мост | `turtlebot3_drive` (после правки не используется) |

Ещё мост переносит `/clock`, `/tf`, `/imu`, `/joint_states` ([весь файл моста][tb-bridge]).

## 7. Фильтр

### Формула

ФНЧ первого порядка в дискретном времени ([Википедия][wiki-lpf], на русском то же самое называется [экспоненциальным сглаживанием][wiki-ru-es]):

```text
y[i] = y[i-1] + α * (x[i] - y[i-1])
```

Здесь x это вход (заданная скорость), y это выход (скорость, которую получает робот), α от 0 до 1. Если взять α = 1 / 2^LGALPHA, умножение превращается в сдвиг вправо на LGALPHA разрядов, и схеме не нужен умножитель.

### Модуль iiravg.v

Файл [`rtl/iiravg.v`][zip-iiravg] из ZipCPU dspfilters, 76 строк, берётся без изменений.

| Строки | Что там |
|---|---|
| [44–46][zip-params] | параметры: `IW` ширина входа, `OW` ширина выхода, `LGALPHA` сдвиг, `RESET_VALUE` значение после сброса |
| [52–54][zip-ports] | порты: `i_clk` такт, `i_reset` сброс, `i_ce` разрешение такта, `i_data` вход, `o_data` выход |
| [64–66][zip-core] | разность входа и выхода и её сдвиг на `LGALPHA` разрядов, то есть умножение на α |
| [68–72][zip-reg] | по фронту такта, если `i_ce = 1`, к выходу прибавляется сдвинутая разность |
| [74][zip-out] | выход это содержимое регистра |

Вход дописывается справа нулями до ширины `OW` (строка 64). Значит, у выхода есть `OW - IW` дробных разрядов, и в установившемся режиме `o_data = i_data * 2^(OW - IW)`.

### Параметры

| Параметр | Значение | Почему |
|---|---|---|
| `IW` | 15 (по умолчанию) | на вход идёт скорость в мм/с, 300 мм/с с запасом помещается |
| `LGALPHA` | 6 | α = 1/64. Постоянная времени около 64 тактов, то есть 0,64 с при такте 10 мс |
| `OW` | 21 | `IW + LGALPHA`, шесть дробных разрядов. Выход нужно делить на 64 |

Параметры задаются при компиляции ключом Verilator [`-G<name>=<value>`][vl-opt-g], сам файл не правится.

Зачем `OW = IW + LGALPHA`. Сдвиг вправо отбрасывает дробную часть, поэтому при подходе к цели снизу прибавка становится нулевой, когда разность меньше 2^LGALPHA единиц регистра, и выход застревает чуть ниже цели. Если оставить `OW = 16` (всего один дробный разряд), то при `LGALPHA = 6` выход остановится примерно на 268 мм/с вместо 300. С шестью дробными разрядами недолёт меньше 1 мм/с: по расчёту выход останавливается на 299,016 мм/с. При торможении до нуля сдвиг отрицательной разности даёт не меньше −1, поэтому выход доходит до нуля точно.

Начальное значение регистра: Verilator по умолчанию заполняет непроинициализированные переменные особым образом, поэтому при компиляции добавляется ключ [`--x-initial 0`][vl-opt-x], и регистр стартует с нуля. Сброс тогда можно не подавать.

### Расчёт ступеньки

Расчёт сделан по формуле модуля с теми же разрядностями, это не измерение. На вход подаётся 300 мм/с, один такт это 10 мс.

| Такт | Время | Выход, мм/с | Доля от 300 |
|---|---|---|---|
| 1 | 10 мс | 4,688 | 1,6 % |
| 64 | 0,64 с | 190,203 | 63 % |
| 148 | 1,48 с | 270,406 | 90 % |
| 193 | 1,93 с | 285,188 | 95 % |
| 303 | 3,03 с | 297,000 | 99 % |
| 399 и дальше | 3,99 с | 299,016 | 99,7 % |

Ускорение на первом такте 4,688 мм/с за 10 мс, то есть 0,47 м/с². Это меньше предела плагина DiffDrive (1,0 м/с²), значит форму разгона задаёт фильтр, а не плагин. Без фильтра робот разгонится до 0,3 м/с примерно за 0,3 с, с фильтром до 95 % скорости примерно за 1,9 с.

## 8. Стенд: Lima, Ubuntu, ROS 2, Gazebo, TurtleBot3

### 8.1 Ubuntu в Lima (на маке)

Lima ставится через Homebrew ([документация Lima][lima-docs]), шаблон `ubuntu-24.04` есть в [списке шаблонов][lima-templates].

```bash
brew install lima
limactl create --name=ros --cpus=6 --memory=8 template:ubuntu-24.04
limactl start ros
limactl shell ros
```

Машине отдаётся 6 ядер и 8 ГБ памяти из 10 и 16. Домашняя папка мака подключается в Ubuntu только для чтения ([настройка по умолчанию][lima-mounts]), поэтому вся работа идёт в домашней папке самой Ubuntu. Готовые файлы (CSV, график) забираются на мак командой [`limactl copy`][lima-copy].

### 8.2 ROS 2 Jazzy

Команды из [официальной инструкции для Ubuntu][ros-install]. Jazzy на Ubuntu 24.04 arm64 поддерживается на первом уровне ([REP 2000][rep2000]).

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

### 8.3 Gazebo, Verilator и Python

Для Jazzy Gazebo Harmonic приходит из репозитория ROS одним пакетом `ros-jazzy-ros-gz` ([страница Gazebo про ROS 2][gz-ros-install]). В e-Manual Gazebo ставится отдельно из репозитория OSRF, здесь это не нужно. Verilator в Ubuntu 24.04 версии 5.020 ([пакет Ubuntu][ubuntu-vl]).

```bash
sudo apt install ros-jazzy-ros-gz verilator build-essential git python3-pandas python3-matplotlib
verilator --version
```

Verilator ставится именно в Ubuntu, а не на мак: C++ модель должна собираться той же версией Verilator, что и его библиотека времени выполнения.

### 8.4 TurtleBot3

Команды из e-Manual, [Quick Start][em-quick] и [Simulation][em-sim], вкладка Jazzy. Отличия: `turtlebot3_simulations` закрепляется на коммите `45633014`, чтобы номера строк совпадали со ссылками в этом README, и добавлен `rosdep` из [учебника ROS 2][ros-rosdep], который доставляет недостающие зависимости.

```bash
source /opt/ros/jazzy/setup.bash
mkdir -p ~/turtlebot3_ws/src
cd ~/turtlebot3_ws/src
git clone -b jazzy https://github.com/ROBOTIS-GIT/DynamixelSDK.git
git clone -b jazzy https://github.com/ROBOTIS-GIT/turtlebot3_msgs.git
git clone -b jazzy https://github.com/ROBOTIS-GIT/turtlebot3.git
git clone -b jazzy https://github.com/ROBOTIS-GIT/turtlebot3_simulations.git
git -C turtlebot3_simulations checkout 45633014a14e8f438495b532a723e4ad45cbbd31

cd ~/turtlebot3_ws
sudo rosdep init
rosdep update
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install

echo 'source /opt/ros/jazzy/setup.bash' >> ~/.bashrc
echo 'source ~/turtlebot3_ws/install/setup.bash' >> ~/.bashrc
echo 'export ROS_DOMAIN_ID=30 #TURTLEBOT3' >> ~/.bashrc
echo 'export TURTLEBOT3_MODEL=burger' >> ~/.bashrc
source ~/.bashrc
```

### 8.5 Проверка стенда до правок

Терминал 1, мир с роботом:

```bash
ros2 launch turtlebot3_gazebo empty_world.launch.py
```

Терминал 2 (новый `limactl shell ros`), координаты робота. Эта команда взята из справки самого `ros2 topic echo` ([echo.py, строки 72–76][ros-echo-field]):

```bash
ros2 topic echo /odom --field pose.pose.position
```

Терминал 3, команда вперёд 0,1 м/с. До правки мост ждёт `TwistStamped`, поэтому отправляется именно он:

```bash
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/TwistStamped "{twist: {linear: {x: 0.1}}}"
```

Если координата `x` во втором терминале растёт, стенд работает. Дальше можно проверить ошибку из раздела 4: остановить публикацию, запустить исходный узел `ros2 run turtlebot3_gazebo turtlebot3_drive` и посмотреть `ros2 topic info /cmd_vel --verbose`. Ожидается, что у издателя тип `Twist`, у подписчика `TwistStamped`, и робот стоит.

## 9. Часть 1: фильтр в Verilator

Все файлы части 1 лежат в одной папке `part1/`, как просил преподаватель.

```bash
git clone https://github.com/StepNine/turtlebot3-mirea.git ~/turtlebot3-mirea
mkdir -p ~/turtlebot3-mirea/part1
cd ~/turtlebot3-mirea/part1
curl -O https://raw.githubusercontent.com/ZipCPU/dspfilters/16d7dc3b23af167759693da9caff7c7111805873/rtl/iiravg.v
cp /usr/share/verilator/examples/make_hello_c/sim_main.cpp .
```

В `sim_main.cpp` из примера Verilator нужно поменять имя модели и вместо пустого цикла подать ступеньку: 400 тактов на входе 300 мм/с, потом 400 тактов ноль. Каждый такт печатается строкой «номер такта, выход в мм/с». Правки относительно [исходного примера][vl-hello-main]:

```diff
 // Include common routines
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
+    // Ступенька: 400 тактов по 300 мм/с, потом 400 тактов 0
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

Компиляция и запуск. Ключ `--cc` выбирает вывод на C++, `--exe` собирает программу вместе с `sim_main.cpp`, `--build` сразу вызывает компилятор ([описание ключей Verilator 5.020][vl-opts]):

```bash
verilator --cc --exe --build -GLGALPHA=6 -GOW=21 --x-initial 0 iiravg.v sim_main.cpp
./obj_dir/Viiravg > step.csv
sed -n '1p;64p;193p;400p;401p;799p' step.csv
```

В папке `obj_dir/` появляется модель на C++ (`Viiravg.h` и остальные файлы) и программа `Viiravg`. Строки 1, 64, 193 и 400 должны совпасть с расчётом из раздела 7, строка 799 должна быть нулевой.

## 10. Часть 2: фильтр внутри узла turtlebot3_drive

Все правки делаются в `~/turtlebot3_ws/src/turtlebot3_simulations/turtlebot3_gazebo/`.

### 10.1 Файл фильтра

```bash
cd ~/turtlebot3_ws/src/turtlebot3_simulations/turtlebot3_gazebo
mkdir hdl
cp ~/turtlebot3-mirea/part1/iiravg.v hdl/
```

### 10.2 Мост: одно слово

[`params/turtlebot3_burger_bridge.yaml`, строка 32][tb-bridge-cmd], как советует комментарий в этой же строке:

```diff
-  ros_type_name: "geometry_msgs/msg/TwistStamped" # If you use Twist, you need to change the type to Twist
+  ros_type_name: "geometry_msgs/msg/Twist" # If you use Twist, you need to change the type to Twist
```

### 10.3 CMakeLists.txt: одно слово и две строки

[Строки 53–60][tb-cmake-drive]. Слово `PUBLIC` нужно из-за правила [CMP0023][cmake-cmp0023] (раздел 4). Две новые строки взяты из [примера cmake_hello_c, строки 26 и 35–37][vl-hello-cmake], в них только своё имя цели, путь к файлу и ключи из части 1:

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

`verilate()` сама вызывает Verilator при сборке пакета и добавляет модель в программу узла.

### 10.4 turtlebot3_drive.hpp: две строки

[Подключения, строки 20–25][tb-hpp-inc], [поля класса, строки 50–62][tb-hpp-members]:

```diff
 #include <tf2/LinearMath/Quaternion.hpp>
+#include "Viiravg.h"
@@
   // ROS timer
   rclcpp::TimerBase::SharedPtr update_timer_;
+  Viiravg filter_;  // модель фильтра из iiravg.v
```

### 10.5 turtlebot3_drive.cpp: тело одной функции

Содержимое `update_callback` ([строки 111–162][tb-updcb], автомат объезда) заменяется. Обращение к модели повторяет пример Verilator: выставить входы, такт 0, `eval()`, такт 1, `eval()`, прочитать выход. Отправка скорости остаётся штатной, через `update_cmd_vel`.

```cpp
void Turtlebot3Drive::update_callback()
{
  // один такт фильтра: на вход скорость из LINEAR_VELOCITY в мм/с
  filter_.i_ce = 1;
  filter_.i_data = LINEAR_VELOCITY * 1000;
  filter_.i_clk = 0;
  filter_.eval();
  filter_.i_clk = 1;
  filter_.eval();
  // на выходе мм/с, умноженные на 64, переводим в м/с
  update_cmd_vel(filter_.o_data / 64000.0, 0.0);
}
```

Подписки на лидар и одометрию, таймер и функцию `update_cmd_vel` никто не трогает.

### 10.6 Сборка и сохранение правок

```bash
cd ~/turtlebot3_ws
colcon build --symlink-install --packages-select turtlebot3_gazebo
source install/setup.bash

mkdir -p ~/turtlebot3-mirea/part2
git -C src/turtlebot3_simulations add -N turtlebot3_gazebo/hdl/iiravg.v
git -C src/turtlebot3_simulations diff > ~/turtlebot3-mirea/part2/turtlebot3_gazebo.patch
```

Патч `part2/turtlebot3_gazebo.patch` хранит все правки части 2 в одном файле. На чистой копии ROBOTIS они повторяются командой `git apply`.

## 11. Запуск и запись одометрии

Делается два прогона с одинаковым стартом, чтобы было с чем сравнить.

**Прогон без фильтра.** Терминал 1: `ros2 launch turtlebot3_gazebo empty_world.launch.py`. Терминал 2, запись одометрии в CSV ([ключи `--csv` и `--no-arr`][ros-echo]):

```bash
ros2 topic echo /odom --csv --no-arr > ~/turtlebot3-mirea/odom_raw.csv
```

Терминал 3, сразу 0,3 м/с (после правки моста отправляется `Twist`):

```bash
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.3}}"
```

Через 5–6 секунд всё останавливается (Ctrl+C во всех терминалах).

**Прогон с фильтром.** Снова мир в терминале 1, запись в `odom_filter.csv` в терминале 2, а в терминале 3 узел:

```bash
ros2 run turtlebot3_gazebo turtlebot3_drive
```

Координаты в консоли во время прогона: `ros2 topic echo /odom --field pose.pose.position`.

**Столбцы CSV.** `--csv` выводит все поля сообщения через запятую в порядке [Odometry.msg][ros-odom], `--no-arr` заменяет массивы ковариаций одной меткой ([convert.py, строки 101–159][ros-csv-code]). Получается: 0 и 1 время (секунды и наносекунды), 2 и 3 имена систем координат, 4–6 положение x, y, z, 7–10 ориентация, 11 метка ковариации, 12 линейная скорость по x.

**График.** Скрипт `scripts/plot_odom.py` собран по [примеру «Line plot» из галереи matplotlib][mpl-line], CSV читается через [pandas.read_csv][pd-read]:

```python
# Скорость робота по одометрии. Основа: пример «Line plot» из галереи matplotlib
import sys
import matplotlib.pyplot as plt
import pandas as pd

fig, ax = plt.subplots()
for name in sys.argv[1:]:
    d = pd.read_csv(name, header=None)
    t = d[0] + d[1] / 1e9                   # время сообщения, с
    ax.plot(t - t[0], d[12], label=name)    # twist.twist.linear.x, м/с
ax.set(xlabel='время, с', ylabel='скорость, м/с', title='Разгон TurtleBot3')
ax.grid()
ax.legend()
fig.savefig('speed.png')
```

```bash
cd ~/turtlebot3-mirea
python3 scripts/plot_odom.py odom_raw.csv odom_filter.csv
```

На маке: `limactl copy ros:~/turtlebot3-mirea/speed.png .`

Время на графике отсчитывается от начала записи, а не от начала движения, поэтому кривые двух прогонов могут быть сдвинуты. Для сравнения важна форма кривой: без фильтра почти излом, с фильтром плавная кривая.

## 12. Результаты

*Заполняется после запуска на стенде: вывод части 1 и сравнение с расчётом, координаты из консоли, оба CSV и график скорости.*

## 13. Итоговый порядок действий

1. На маке поставить Lima и создать машину `ros` с Ubuntu 24.04 (раздел 8.1).
2. В Ubuntu поставить ROS 2 Jazzy, `ros-jazzy-ros-gz`, Verilator и Python-библиотеки (8.2, 8.3).
3. Собрать TurtleBot3 по e-Manual, `turtlebot3_simulations` на коммите `45633014` (8.4).
4. Запустить пустой мир, проехать вперёд командой `TwistStamped`, убедиться, что координаты меняются (8.5).
5. Часть 1: скачать `iiravg.v`, скопировать `sim_main.cpp` из примеров Verilator, внести правки, скомпилировать, сверить вывод с расчётом (раздел 9).
6. Часть 2: положить `iiravg.v` в `hdl/`, поменять одно слово в мосте, одно слово и две строки в CMakeLists, две строки в `.hpp`, тело `update_callback` в `.cpp`, собрать пакет, сохранить патч (раздел 10).
7. Сделать прогон без фильтра и прогон с фильтром, записать оба CSV (раздел 11).
8. Построить график, перенести файлы на мак, заполнить раздел 12.

## 14. Сколько своего кода

| Где | Что своё | Объём |
|---|---|---|
| `iiravg.v` | ничего, параметры заданы ключами Verilator | 0 строк |
| `part1/sim_main.cpp` | цикл со ступенькой и печатью, имя модели | около 12 строк |
| `turtlebot3_burger_bridge.yaml` | `TwistStamped` на `Twist` | 1 слово |
| `CMakeLists.txt` | `PUBLIC` и две строки по примеру Verilator | 1 слово и 2 строки |
| `turtlebot3_drive.hpp` | подключение модели и поле класса | 2 строки |
| `turtlebot3_drive.cpp` | тело `update_callback` | 7 строк кода и 2 комментария |
| `scripts/plot_odom.py` | график по примеру matplotlib | 12 строк |

## 15. Что может пойти не так

- **Окно Gazebo.** `empty_world.launch.py` всегда запускает окно Gazebo ([строка 54][tb-empty]), отключить его аргументом нельзя. У машины Lima нет экрана, поэтому окно, скорее всего, не откроется. Сервер симуляции запускается отдельно ([строка 47][tb-empty]) и должен работать без окна. Проверяется на шаге 8.5.
- **Лидар.** В `model.sdf` лидар типа `gpu_lidar`, его лучи считает графика. В виртуальной машине без видеокарты это делает процессор, симуляция может идти медленнее реального времени. Для задачи лидар не нужен, но он остаётся в модели, потому что модель не правится.
- **Время.** Таймер узла создан через `create_wall_timer` ([строка 58][tb-timer]) и идёт по часам компьютера, а время в CSV это время симуляции. Если Gazebo идёт медленнее реального времени, по времени симуляции фильтр будет выглядеть быстрее расчёта. Для дискретной модели это не ошибка, такт всё равно один на одно срабатывание таймера, но в отчёте стоит записать, во сколько раз симуляция медленнее.
- **Скорость.** Узел задаёт 0,3 м/с, а у настоящего Burger предел 0,22 м/с. В SDF предела скорости нет, поэтому в симуляции робот едет быстрее настоящего. Если нужно как у настоящего, меняется одно число в [строке 34 .hpp][tb-hpp-lin].
- **Версия Verilator.** Модель и библиотека Verilator должны быть одной версии, поэтому всё компилируется внутри Ubuntu, а не на маке.

## 16. Источники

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
17. REP 2000, платформы ROS 2: https://www.ros.org/reps/rep-2000.html
18. ROS 2 Jazzy, учебник по rosdep: https://docs.ros.org/en/jazzy/Tutorials/Intermediate/Rosdep.html
19. Gazebo, установка вместе с ROS: https://gazebosim.org/docs/all/ros_installation
20. gz-sim, плагин DiffDrive: https://github.com/gazebosim/gz-sim/blob/5db0607bbd5f811699360c22f255703e0642a344/src/systems/diff_drive/DiffDrive.cc
21. ros2cli, ros2 topic echo: https://github.com/ros2/ros2cli/blob/0b0bef7982613a1ef14f2aa260829df88bd9cdb6/ros2topic/ros2topic/verb/echo.py
22. rosidl_runtime_py, message_to_csv: https://github.com/ros2/rosidl_runtime_py/blob/jazzy/rosidl_runtime_py/convert.py
23. nav_msgs/Odometry: https://github.com/ros2/common_interfaces/blob/jazzy/nav_msgs/msg/Odometry.msg

Lima и Python:

24. Lima, документация: https://lima-vm.io/docs/
25. Lima, шаблоны: https://lima-vm.io/docs/templates/
26. Lima, limactl copy: https://lima-vm.io/docs/reference/limactl_copy/
27. matplotlib, Line plot: https://matplotlib.org/stable/gallery/lines_bars_and_markers/simple_plot.html
28. pandas.read_csv: https://pandas.pydata.org/docs/reference/api/pandas.read_csv.html

[tb-tree]: https://github.com/ROBOTIS-GIT/turtlebot3_simulations/tree/45633014a14e8f438495b532a723e4ad45cbbd31
[tb-license]: https://github.com/ROBOTIS-GIT/turtlebot3_simulations/blob/45633014a14e8f438495b532a723e4ad45cbbd31/LICENSE
[tb-cpp]: https://github.com/ROBOTIS-GIT/turtlebot3_simulations/blob/45633014a14e8f438495b532a723e4ad45cbbd31/turtlebot3_gazebo/src/turtlebot3_drive.cpp
[tb-pub]: https://github.com/ROBOTIS-GIT/turtlebot3_simulations/blob/45633014a14e8f438495b532a723e4ad45cbbd31/turtlebot3_gazebo/src/turtlebot3_drive.cpp#L42
[tb-timer]: https://github.com/ROBOTIS-GIT/turtlebot3_simulations/blob/45633014a14e8f438495b532a723e4ad45cbbd31/turtlebot3_gazebo/src/turtlebot3_drive.cpp#L58
[tb-updcmd]: https://github.com/ROBOTIS-GIT/turtlebot3_simulations/blob/45633014a14e8f438495b532a723e4ad45cbbd31/turtlebot3_gazebo/src/turtlebot3_drive.cpp#L98-L105
[tb-updcb]: https://github.com/ROBOTIS-GIT/turtlebot3_simulations/blob/45633014a14e8f438495b532a723e4ad45cbbd31/turtlebot3_gazebo/src/turtlebot3_drive.cpp#L110-L162
[tb-hpp-inc]: https://github.com/ROBOTIS-GIT/turtlebot3_simulations/blob/45633014a14e8f438495b532a723e4ad45cbbd31/turtlebot3_gazebo/include/turtlebot3_gazebo/turtlebot3_drive.hpp#L20-L25
[tb-hpp-lin]: https://github.com/ROBOTIS-GIT/turtlebot3_simulations/blob/45633014a14e8f438495b532a723e4ad45cbbd31/turtlebot3_gazebo/include/turtlebot3_gazebo/turtlebot3_drive.hpp#L34
[tb-hpp-members]: https://github.com/ROBOTIS-GIT/turtlebot3_simulations/blob/45633014a14e8f438495b532a723e4ad45cbbd31/turtlebot3_gazebo/include/turtlebot3_gazebo/turtlebot3_drive.hpp#L50-L62
[tb-cmake-drive]: https://github.com/ROBOTIS-GIT/turtlebot3_simulations/blob/45633014a14e8f438495b532a723e4ad45cbbd31/turtlebot3_gazebo/CMakeLists.txt#L51-L60
[tb-bridge]: https://github.com/ROBOTIS-GIT/turtlebot3_simulations/blob/45633014a14e8f438495b532a723e4ad45cbbd31/turtlebot3_gazebo/params/turtlebot3_burger_bridge.yaml
[tb-bridge-cmd]: https://github.com/ROBOTIS-GIT/turtlebot3_simulations/blob/45633014a14e8f438495b532a723e4ad45cbbd31/turtlebot3_gazebo/params/turtlebot3_burger_bridge.yaml#L30-L34
[tb-sdf]: https://github.com/ROBOTIS-GIT/turtlebot3_simulations/blob/45633014a14e8f438495b532a723e4ad45cbbd31/turtlebot3_gazebo/models/turtlebot3_burger/model.sdf#L376-L398
[tb-lidar]: https://github.com/ROBOTIS-GIT/turtlebot3_simulations/blob/45633014a14e8f438495b532a723e4ad45cbbd31/turtlebot3_gazebo/models/turtlebot3_burger/model.sdf#L135-L160
[tb-urdf]: https://github.com/ROBOTIS-GIT/turtlebot3_simulations/blob/45633014a14e8f438495b532a723e4ad45cbbd31/turtlebot3_gazebo/urdf/turtlebot3_burger.urdf
[tb-empty]: https://github.com/ROBOTIS-GIT/turtlebot3_simulations/blob/45633014a14e8f438495b532a723e4ad45cbbd31/turtlebot3_gazebo/launch/empty_world.launch.py#L43-L55
[tb-spawn]: https://github.com/ROBOTIS-GIT/turtlebot3_simulations/blob/45633014a14e8f438495b532a723e4ad45cbbd31/turtlebot3_gazebo/launch/spawn_turtlebot3.launch.py
[tb-world]: https://github.com/ROBOTIS-GIT/turtlebot3_simulations/blob/45633014a14e8f438495b532a723e4ad45cbbd31/turtlebot3_gazebo/worlds/empty_world.world
[tb-package]: https://github.com/ROBOTIS-GIT/turtlebot3_simulations/blob/45633014a14e8f438495b532a723e4ad45cbbd31/turtlebot3_gazebo/package.xml
[tb-pr262]: https://github.com/ROBOTIS-GIT/turtlebot3_simulations/pull/262
[tb-pr262-ctor]: https://github.com/UoY-RoboStar/turtlebot3_simulations/blob/148882bea1df18ecc113f51d8daafabac38d6ba0/turtlebot3_gazebo/src/turtlebot3_drive.cpp#L44
[em-quick]: https://emanual.robotis.com/docs/en/platform/turtlebot3/quick-start/
[em-sim]: https://emanual.robotis.com/docs/en/platform/turtlebot3/simulation/
[em-features]: https://emanual.robotis.com/docs/en/platform/turtlebot3/features/
[gz-dd]: https://github.com/gazebosim/gz-sim/blob/5db0607bbd5f811699360c22f255703e0642a344/src/systems/diff_drive/DiffDrive.cc#L633-L637
[zip-iiravg]: https://github.com/ZipCPU/dspfilters/blob/16d7dc3b23af167759693da9caff7c7111805873/rtl/iiravg.v
[zip-license]: https://github.com/ZipCPU/dspfilters/blob/16d7dc3b23af167759693da9caff7c7111805873/rtl/iiravg.v#L14-L35
[zip-params]: https://github.com/ZipCPU/dspfilters/blob/16d7dc3b23af167759693da9caff7c7111805873/rtl/iiravg.v#L44-L46
[zip-ports]: https://github.com/ZipCPU/dspfilters/blob/16d7dc3b23af167759693da9caff7c7111805873/rtl/iiravg.v#L52-L54
[zip-core]: https://github.com/ZipCPU/dspfilters/blob/16d7dc3b23af167759693da9caff7c7111805873/rtl/iiravg.v#L64-L66
[zip-reg]: https://github.com/ZipCPU/dspfilters/blob/16d7dc3b23af167759693da9caff7c7111805873/rtl/iiravg.v#L68-L72
[zip-out]: https://github.com/ZipCPU/dspfilters/blob/16d7dc3b23af167759693da9caff7c7111805873/rtl/iiravg.v#L74
[zip-blog]: https://zipcpu.com/dsp/2017/08/19/simple-filter.html
[wiki-lpf]: https://en.wikipedia.org/wiki/Low-pass_filter#Simple_infinite_impulse_response_filter
[wiki-ru-es]: https://ru.wikipedia.org/wiki/Экспоненциальное_сглаживание
[vl-hello-main]: https://github.com/verilator/verilator/blob/v5.020/examples/make_hello_c/sim_main.cpp
[vl-hello-cmake]: https://github.com/verilator/verilator/blob/v5.020/examples/cmake_hello_c/CMakeLists.txt#L26-L37
[vl-cfg-link]: https://github.com/verilator/verilator/blob/v5.020/verilator-config.cmake.in#L337-L343
[vl-opts]: https://github.com/verilator/verilator/blob/v5.020/docs/guide/exe_verilator.rst
[vl-opt-g]: https://github.com/verilator/verilator/blob/v5.020/docs/guide/exe_verilator.rst#L590-L599
[vl-opt-x]: https://github.com/verilator/verilator/blob/v5.020/docs/guide/exe_verilator.rst#L1637-L1652
[ubuntu-vl]: https://packages.ubuntu.com/noble/verilator
[ubuntu-vl-files]: https://packages.ubuntu.com/noble/all/verilator/filelist
[cmake-cmp0023]: https://cmake.org/cmake/help/latest/policy/CMP0023.html
[ros-install]: https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html
[rep2000]: https://www.ros.org/reps/rep-2000.html
[ros-rosdep]: https://docs.ros.org/en/jazzy/Tutorials/Intermediate/Rosdep.html
[gz-ros-install]: https://gazebosim.org/docs/all/ros_installation
[ros-echo]: https://github.com/ros2/ros2cli/blob/0b0bef7982613a1ef14f2aa260829df88bd9cdb6/ros2topic/ros2topic/verb/echo.py#L62-L90
[ros-echo-field]: https://github.com/ros2/ros2cli/blob/0b0bef7982613a1ef14f2aa260829df88bd9cdb6/ros2topic/ros2topic/verb/echo.py#L72-L76
[ros-csv-code]: https://github.com/ros2/rosidl_runtime_py/blob/jazzy/rosidl_runtime_py/convert.py#L101-L159
[ros-odom]: https://github.com/ros2/common_interfaces/blob/jazzy/nav_msgs/msg/Odometry.msg
[lima-docs]: https://lima-vm.io/docs/
[lima-templates]: https://lima-vm.io/docs/templates/
[lima-mounts]: https://github.com/lima-vm/lima/blob/v2.3.0/templates/_default/mounts.yaml
[lima-copy]: https://lima-vm.io/docs/reference/limactl_copy/
[mpl-line]: https://matplotlib.org/stable/gallery/lines_bars_and_markers/simple_plot.html
[pd-read]: https://pandas.pydata.org/docs/reference/api/pandas.read_csv.html
