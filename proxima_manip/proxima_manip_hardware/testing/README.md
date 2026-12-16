# Test moteusów

W tym katalogu (`config/`, `launch/`, `urdf/`) są pliki `moteus_test*`: xacro, kontrolery i launch do testu samego hardware interface (3 × moteus, CAN ID 1–3).

Stan kodu: `MoteusSystem` łączy się z moteusami, odczytuje pozycję, prędkość i moment oraz wysyła komendy pozycji. Silnikami steruje Joint Trajectory Controller (JTC). Komendy można wysyłać na dwa sposoby:
- publikując na topic `/joint_trajectory_controller/joint_trajectory`,
- suwakami w rqt.

### Przygotowanie (jednorazowo)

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
colcon build --packages-select proxima_manip_hardware
source install/setup.bash
```

### Test bez silników

Sprawdza, czy URDF, launch i kontrolery działają:
```bash
ros2 launch proxima_manip_hardware moteus_test.launch.py use_mock_hardware:=true
```

### Test z silnikami

```bash
ros2 launch proxima_manip_hardware moteus_test.launch.py
```

W logach powinny pojawić się 3 linie `Moteus id X OK: ...`.

W drugim terminalu (po `source install/setup.bash`):
```bash
ros2 control list_hardware_components
ros2 topic echo /joint_states
```
Po obróceniu wału ręką pozycja odpowiedniego jointa powinna się zmieniać (w radianach).

### Sterowanie silnikami

Launch uruchamia oba kontrolery: `joint_state_broadcaster` i `joint_trajectory_controller`. Bez komend JTC trzyma aktualną pozycję.

Sprawdź w drugim terminalu (po `source install/setup.bash`), czy oba kontrolery są `active`:
```bash
ros2 control list_controllers
```

Sterowanie przez publikowanie komend:
```bash
ros2 topic pub --once /joint_trajectory_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory \
  "{joint_names: [joint1, joint2, joint3], points: [{positions: [P1, P2, P3], time_from_start: {sec: 4}}]}"
```
- `P1`–`P3` to docelowe pozycje w radianach. Zacznij od aktualnych pozycji z `/joint_states` i zmieniaj je o małe wartości (np. 0.1).
- Ruch trwa tyle, ile ustawisz w `time_from_start`.

Sterowanie suwakami:
- uruchom `rqt` z terminala systemowego (nie z VS Code),
- Plugins → Robot Tools → Joint trajectory controller,
- wybierz `joint_trajectory_controller` i włącz suwaki.

Moment jest ograniczony argumentem `effort_max` (domyślnie 50.0 Nm). Przy pierwszym uruchomieniu na sprzęcie podaj mniejszą wartość, np. `effort_max:=1.0`, i zwiększaj ją dopiero, gdy wszystko działa.

### Zatrzymanie

Ctrl+C w terminalu z launchem. Przy zamknięciu `MoteusSystem` przełącza silniki w tryb brake: silniki nie trzymają pozycji, ale hamują, więc obciążony przegub opada powoli, a nie spada.

### Gdy coś nie działa

- Brak kontrolerów: zainstaluj `ros-jazzy-ros2-controllers` (i opcjonalnie `ros-jazzy-rqt-joint-trajectory-controller` do suwaków).

- `Permission denied` przy fdcanusb: wykonaj krok z udev.
- `No reply from moteus id X`: sprawdź silnik poza ROS-em:
```bash
  python3 -m moteus.moteus_tool --target X --info
```
