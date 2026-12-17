# proxima_manip
Pakiety ROS 2 do sterowania manipulatorem łazika Proxima: interfejsy sprzętowe ros2_control (moteus, Dynamixel), konfiguracja MoveIt, pliki launch i firmware Dynamixeli.

Manipulator działa w namespace `/manip`, z własnym controller_managerem (`/manip/controller_manager`).
Baza ma swój w `/base` ([proxima_base_bringup](../proxima_base/proxima_base_bringup)). Tematy
manipulatora mają prefiks `/manip/` (`/manip/joint_states`, `/manip/arm_controller/...`,
`/manip/servo_node/...`), TF jest globalne. Cały robot (baza + manipulator) startuje z
[proxima_bringup](../proxima_bringup).

## Test manipulatora

Stan kodu: Działa

### Sterowanie (pad PS5, XBOX może być analogicznie)
* joint_1 --> lewa gałka poziomo
* joint_2 --> lewa gałka pionowo
* joint_3 --> prawa gałka pionowo
* joint_4 --> prawa gałka poziomo
* joint_5 --> lewy bumper + lewa gałka ...
* joint_6 --> lewy bumper + lewa gałka ...

### 0. Przygotowanie (jednorazowo, dla sprzętu fizycznego)

Dostęp do fdcanusb bez roota:
```bash
echo 'SUBSYSTEM=="tty", ATTRS{manufacturer}=="mjbots", ATTRS{product}=="fdcanusb", MODE="0666", SYMLINK+="fdcanusb"' \
  | sudo tee /etc/udev/rules.d/99-fdcanusb.rules
sudo udevadm control --reload-rules && sudo udevadm trigger
```
Po wykonaniu odłącz i podłącz fdcanusb ponownie.

### Build

```bash
source /opt/ros/jazzy/setup.bash
colcon build
source install/setup.bash
```

### 1.a Test bez silników

Sprawdza, czy URDF, launch i kontrolery działają:

Terminal 1:
```bash
ros2 launch proxima_manip_bringup proxima_manip.launch.py use_mock:=true use_rviz:=true
```

### 1.b Test z silnikami

#### Uruchomienie dynamixeli
Sprawdzenie portu:
```bash
ls /dev
```

Konfiguracja (ustawić wybrany port ACM)
```bash
sudo slcand -o -c -s8 /dev/ttyACM0 can0
sudo ip link set up can0
candump can0
```

Powinny pojawiać się wiadomości z CANa

Nowy terminal
```bash
source install/setup.bash
ros2 launch proxima_manip_bringup proxima_manip.launch.py use_rviz:=true
```

Sprawdzenie, że kontrolery działają:
joint_state_broadcaster i JTC powinny być active (też inny terminal)

```bash
source install/setup.bash
ros2 control list_controllers -c /manip/controller_manager
```

### 2a. Sterowanie padem (tak samo dla sprzętu fizycznego i w rviz)
Terminal (sterowanie padem):
```bash
source install/setup.bash
ros2 launch proxima_telop telop.launch.py use_sim_time:=false
```

Tryb wejścia moveit_servo (jointy / twist) ustawia `joystick_control` sam, po przejściu w tryb
ramienia (X) i przy zmianie trybu jointy (Back) / kartezjański (Start). Ręcznie:
```bash
ros2 service call /manip/servo_node/switch_command_type moveit_msgs/srv/ServoCommandType "{command_type: 0}"
```

Na padzie trojkąt + L2

Do sprawdzenia, czy pad działa:
```bash
ros2 topic echo /joy
ros2 topic echo /manip/servo_node/delta_joint_cmds
ros2 topic echo /manip/servo_node/delta_twist_cmds
```

### 2b. Planowanie ruchu w rviz
Pad musi być odłączony od komputera

RViz z MoveIt startuje z `use_rviz:=true`. Do już działającego systemu (`proxima_manip.launch.py` albo `proxima_bringup`) można go dołączyć osobno:
```bash
ros2 launch proxima_manip_bringup moveit_rviz.launch.py
```

* W zakładce joints ustawiamy docelowe pozycje jointów
* W zakładce planning klikamy Plan + Execute

### 3. Zatrzymanie
Ctrl + C w terminalu z launchem

### Gdy coś nie działa
Prawdopodobnie trzeba będzie pobrać pakiety:
- ros-jazzy-ros2-controllers (controller_manager, joint_state_broadcaster, joint_trajectory_controller)


- `Permission denied` przy fdcanusb: wykonaj krok z udev.
- `No reply from moteus id X`: sprawdź silnik poza ROS-em:
```bash
python3 -m moteus.moteus_tool --target X --info
```
