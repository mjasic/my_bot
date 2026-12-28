## Srodowiska
- PC: `~/dev_ws` (symulacja Gazebo, RViz, joy_node i teleop; dongle pada jest na PC). `mjasic@jasicPC`.
- Pi 5: `~/ros2_ws` (prawdziwy robot, dostep przez SSH). `mjasic@RPi5`, logowanie: `ssh mjasic@192.168.1.19`.
- Pakiet `my_bot` (repo github.com/mjasic/my_bot, galaz main, remote SSH). Plugin ros2_control `diffdrive_arduino` (fork Josha Newansa, galaz humble) ma lokalny commit z winda; nie ma prawa push, lata jest w `my_bot/patches/diffdrive_arduino_lift.patch`.
- Auth do GitHub tylko przez SSH, uzytkownik nie chce sie logowac tokenami. Nie dopisuj Co-Authored-By do commitow.

## Dziala (potwierdzone na prawdziwym robocie)
- ESP32 (PID z feedforward, enkodery, serial `e`, `m L R`, `o`, `r`, `u`, `s`, `l <pwm>`), odometria, IMU+EKF, lidar RPLidar A1, SLAM, AMCL, Nav2 z `nav2_params_real.yaml` i mapa `maps/real_map2.yaml`.
- Winda (2 silowniki liniowe na MDD3A, piny ESP32 22/23): z pada os 7 przez `scripts/lift_joy.py` -> `/lift_cmd` (Int16) -> plugin. Timeout 500 ms. Wymaga `autorepeat_rate:=20.0` w joy_node (do dodania na stale w konfiguracji).
- Lidar nie kreci sie bez potrzeby: `scripts/lidar_toggle.py` (start gdy pojawi sie subskrybent /scan lub przytrzymanie przycisku 3 przez 1 s, stop po 2 s przytrzymania) + systemd `lidar-guard` (`/usr/local/bin/lidar_guard.py`) trzyma DTR zeby silnik nie startowal po zamknieciu portu.
- Kamera Pi Camera 3 (`launch/pi_cam.launch.py`): camera_ros, 640x480, 15 fps, jpeg_quality 40, orientation 180 (obraz prosto), AfMode 0 + LensPosition 1.5, apriltag_node (config/apriltag.yaml, tag36h11). `/detections` leci 15 Hz z opoznieniem ok. 0,033 s.
- Symulacja: docking dziala (DockRobot success), staging 1 m przed dokiem (staging_x_offset -1.0).
- Symulacja, 2 docki (2026-11-20): `home_dock` (tag id 0, frame `dock_tag`, box_1) i `dock_1` (tag id 1 na wschodniej scianie box; od 2026-12-28 zastapiony stacja `stacja_1`, patrz nizej). dock_tour.py ma parametr `types` (plugin kazdego docka, do undocku). Misja dock -> undock -> dock: `ros2 run my_bot dock_tour.py --ros-args -p use_sim_time:=true` (`loops`, `start_docked:=true` gdy robot stoi w docku). Skrypt przed kazdym dokiem przelacza parametr `tag_frame` w `detected_dock_pose_publisher` (SimpleChargingDock w Jazzy ma jeden topik detected_dock_pose).
- Sim jezdzi jak samochod (2026-11-20, uzytkownik nie chce obrotow w miejscu - oscylacje): planer Smac Hybrid-A* `DUBIN` (tylko przodem, `minimum_turning_radius 0.35`), sam RPP bez RotationShim (`use_rotate_to_heading: false`, `allow_reversing: false`), BT `navigate_w_recovery_and_replanning_only_if_path_becomes_invalid.xml` (przeliczanie co 1 s dawalo nowe manewry przy celu), goal tolerance 0.10 m / 0.15 rad (przy 0.25/0.4 tag wypadal z kadru w staging), inflation 0.35. Reeds-Shepp odrzucony - robil manewry przod/tyl. Test: 2/2 dokowania, 7 m przodem, ~0 tylem, 1 st. obrotu w miejscu. Przy scianie (start w docku bez undocku) nie da sie zawrocic - planer nie znajduje sciezki i ratuje recovery Spin.

- Model z CAD (2026-11-20): meshe w `meshes/` (uproszczone z eksportu Fusion, uklad base_link w m), tylko visual - kolizje i masy dalej z prostych bryl. Kinect w obudowie na szczycie masztu (-0.178, 0, 0.389).
- Model ROBOT2 (2026-12-28, pendrive `DYSK USB/ROBOT2`, NIE stary katalog `robot`): eksport Fusion w cm, uklad CAD -> base_link: x-22.5, y+12, z+0.5, /100. Konwersja z uproszczeniem (klasteryzacja wierzcholkow 1.5-3 mm). Nowy korpus (maszt jako rama 0.071x0.096, z 0.10-0.36, kolizja zaktualizowana) i winda: rama 0.302x0.240 + 2 szyny klinowe y +-0.090..0.120, wierzch 0.1362 dol / 0.1662 gora. Kola i lidar bez zmian.
- Stacja platformy w sim (2026-12-28): `models/stacja_platformy` (uklad = base_link zadokowanego robota) w miejscu dawnego dock_1, pose (1.755, 2.034, pi); dock `stacja_1`, osobny plugin `platform_station` (translation_x -0.53 jak na robocie, docking_threshold 0.02). Tag id 1 (`dock_tag_1`) na tabliczce 0.53 m przed osia kol. Platforma `models/platforma` (0.7 kg przyjete) spawnowana przez launch_sim na windzie (`platform:=false` wylacza). Geometria: winda w gorze -> spod ramy platformy 0.184, polki stacji 0.175 (9 mm luzu), po opuszczeniu klin 22 mm pod rowkiem; luz boczny ramy ok. 1.3 cm/strone.
- Misja odstawienia: `ros2 run my_bot platform_dropoff.py --ros-args -p use_sim_time:=true` (winda gora -> dock stacja_1 -> winda dol -> undock tylem). Test 2026-12-28: robot 1 cm przed dokiem, platforma 6 mm od pozycji CAD, 0.5 st. Platforma nie slizga sie na szynach podczas jazdy (<0.5 mm).
- UWAGA tagi w sim: tekstura tag36_11_*_400.png ma biala ramke (czarny 320/400 px). Stare modele `apriltag_36h11_*` (box 0.08) maja czarny kwadrat 0.064 m, apriltag zawyza odleglosc 1.25x - home_dock -0.40 jest dobrany pod ten blad. Tag stacji ma box 0.10 = czarny 0.08 (jak prawdziwy).
- Test sim: initialpose AMCL trzeba wyslac zaraz po starcie nav_sim (global_costmap ma timeout ok. 60 s, inaczej "Aborting bringup" i docking_server odrzuca cel). W logach launch kolory ANSI - grep -a.
- Meshe z konwertera musza miec normalne (vn) - bez nich Gazebo rysuje wszystko jednolicie bialo bez krawedzi (2026-12-28 dopisane plaskie normalne). Biale materialy CAD przyciemnione do 0.72, platforma niebieska.
- Sterownik NVIDIA 595-open (2026-12-28, jadro 7.0.0-56; w GRUB domyslny jest Windows - wybierac Ubuntu). Laptop PRIME on-demand: launch_sim `gpu:=true` (domyslnie) ustawia offload (__NV_PRIME_RENDER_OFFLOAD, __GLX_VENDOR_LIBRARY_NAME, EGL vendor nvidia) dla gz - serwer i GUI renderuja na RTX 3060.
- launch_sim `headless:=true`: gz -s bez okna; z gpu:=true dodaje `--headless-rendering` (EGL na NVIDIA poprawny, 119 trafien lidaru jak w GUI, nie potrzebuje DISPLAY). Z gpu:=false render GLX na ekranie - EGL na Intel/nouveau gubil obiekty w gpu_lidar (45 zamiast 119), AMCL odplywal 0.4 m.
- Tempo: `rtf:=N` (0 = bez limitu) i `step:=S` (krok fizyki, domyslnie 0.001) przez serwis set_physics - MUSI dostac gravity, inaczej gz zeruje grawitacje i robot/platforma odlatuja. Gazebo robi ok. 2000 krokow/s (jeden watek fizyki, nie karta), wiec maks. tempo ~ 2000*step: 1 ms -> 2x, 2 ms -> 3.9x, 4 ms -> 7.7x. Misja z Nav2: krok 2 ms 18 s, 4 ms 13 s (vs 53 s przy 1x), platforma <1 cm; krok 8 ms - dokowanie 6 cm w bok, Nav2 nie nadaza.
- Testy headless: `ros2 run my_bot sim_dropoff_test.sh -i ID -m MISJE -r RTF -s KROK` (wlasne ROS_DOMAIN_ID 50+ID i GZ_PARTITION, nie widzi sim uzytkownika; miedzy misjami gz set_pose robota/platformy, initialpose i czyszczenie costmap - bez czyszczenia "Start occupied"). Rownolegle: `ros2 run my_bot sim_dropoff_parallel.sh` (domyslnie 4 instancje x 3 misje, rtf 3, krok 4 ms): 12 dokowan w 195 s, 11/12 (12. tylko blad odczytu pozy, poprawione). Bez limitu rtf przy 4 instancjach 2/4 gubily taga (kod 904, 16 rdzeni przeciazone). Start instancji (gz + Nav2) ok. 40 s.
- Zrzut ekranu z GUI Gazebo: `gz service -s /gui/screenshot` z data = katalog; kamera GUI: `/gui/move_to/pose` (gz.msgs.GUICamera).
- Winda w sim (2026-11-20): `lift_joint` prismatic 0-0.030 m (na prawdziwym robocie fixed, `lift_up:=true` do RViz), kontroler `lift_cont` (velocity), `scripts/lift_sim.py` zamienia `/lift_cmd` na predkosc (8 mm/s przy PWM 255, timeout 0.5 s) i pilnuje krancowek z /joint_states. Limit w URDF celowo szerszy (-0.005..0.035) - DART zakleszcza joint sterowany predkoscia stojacy na limicie. Pad: krzyzak gora/dol jak na robocie (`lift_joy.py`).

## WAZNE zasady dla kamery
- NIGDY nie subskrybuj `/camera/image_raw` zdalnie (z PC) - surowe 1,2 MB/klatke przez Wi-Fi dlawi wezel kamery (publikuje reliable) i opoznienie rosnie do ~1-1,5 s, a rate spada do 5 Hz. Lokalnie na Pi (apriltag) jest OK.
- Podglad na PC: `python3 ~/cam_view.py` (odbiera `/camera/image_raw/compressed` best effort, publikuje `/camera/image_view`), w RViz Image Topic `/camera/image_view`. `image_transport republish` w Jazzy nie dziala jak oczekiwano (ignoruje argumenty pozycyjne, wymaga parametrow in_transport/out_transport, u nas i tak nie podlaczalo sie).
- Nie ustawiaj qos_overrides best_effort na raw - apriltag subskrybuje reliable i przestaje dostawac klatki.
- Nav2 dockowanie wymaga swiezosci detekcji < external_detection_timeout (1.0 s).

## Uruchamianie prawdziwego robota (Pi)
1. `ros2 launch my_bot launch_robot.launch.py use_camera:=true`
2. `ros2 launch my_bot nav_real.launch.py` (AMCL + map_server na real_map2 + Nav2, bond_timeout 10 s) i w ciagu ~60 s "2D Pose Estimate" w RViz, inaczej global_costmap nie wstanie.
3. Dokowanie: `ros2 action send_goal /dock_robot nav2_msgs/action/DockRobot "{use_dock_id: true, dock_id: home_dock, navigate_to_staging_pose: true}"` - uruchamiac NA PI (nie z PC), wtedy zerwane Wi-Fi nie przerywa dokowania.
- Na PC: RViz `config/nav.rviz`, pad: `ros2 run joy joy_node --ros-args --params-file config/joystick.yaml` + `ros2 run teleop_twist_joy teleop_node` (remap /cmd_vel -> /cmd_vel_joy). NIE `joystick.launch.py` - startuje drugi twist_mux.
- Pad idzie przez Wi-Fi: przy zerwanym Wi-Fi robota nie da sie zatrzymac padem (twist_mux sam zatrzymuje po 0.5 s braku komend). Do rozwazenia: dongle pada w Pi.
- Wi-Fi Pi: power save wylaczony (nmcli 802-11-wireless.powersave 2) - z wlaczonym lacze zrywalo sie na dziesiatki sekund.
- Pi bez RTC: po starcie poczekac na `timedatectl` "System clock synchronized: yes" (ok. 1 min), inaczej TF na PC sie rozjezdza.

## Docking na prawdziwym robocie (stan 2026-11-11)
Dziala pelne dokowanie z Nav2: z 1.6-1.9 m w 20-27 s, dokladnosc ok. 1 cm w odleglosci, 1-2 cm w bok.
Poprawki Nav2 w `nav2_params_real.yaml` potrzebne do tego: `rotate_to_goal_heading: true` (bez tego oscylacje przy obrocie przed dockiem), `default_server_timeout: 200` (20 ms - planner nie zdazal potwierdzic celu na Pi, robot stal mimo zaplanowanej sciezki), `PoseProgressChecker` (obrot w miejscu liczy sie jako postep).
- Tag tag36h11 id 0, czarny kwadrat 80 mm, na wysokosci obiektywu. `config/apriltag.yaml`: `decimate: 2.0` (z 1.0 apriltag zjadal 77% rdzenia i przy przeciazonym Pi gubil detekcje).
- Kamera: `sensor_mode 2304:1296` (pelna matryca), 768x432, HFOV 67.5 st. (wczesniej 640x480 z trybu 1536x864 = tylko 36 st. i tag wypadal z kadru przy korekcie). Kalibracja szachownica 9x6/25 mm, rms 0.19 px, fx ~574.
- Ekspozycja stala 8 ms (`ExposureTimeMode 1`, `ExposureTime 8000`, gain auto): przy auto ekspozycji w obrocie 0.3 rad/s tag byl wykrywany w 3-6/18 klatek, z 8 ms 18/18.

- Kamera w URDF: x 0.265, z 0.055 od base_link (base_link = podloga pod osia kol), zmierzone linijka.
- `pi_cam.launch.py`: `frame_id: camera_link_optical` (domyslnie camera_ros daje `camera` i TF do taga nie powstaje) + `detected_dock_pose_publisher`. Uruchamiac `launch_robot.launch.py use_camera:=true`.
- `nav2_params_real.yaml` docking: home_dock `[-0.618, -0.063, -1.597]` (real_map2), `external_detection_translation_x: -0.53` (oś kol 53 cm od taga, obiektyw 27 cm - blizej tag nie miesci sie w kadrze), `staging_x_offset: -0.45` (za dockiem ok. 1 m do sciany), `docking_threshold: 0.03`, `max_retries: 0` (retry cofa na slepo do staging - robot walil w sciany), `use_collision_detection: true`.
- Nie dawac komentarzy z dwukropkiem w xacro - launch_robot parsuje robot_description jako YAML i sie wywala.

Do zrobienia: pelne dokowanie z nawigacja do staging z drugiego konca pokoju; ewentualnie stacja ladowania (use_battery_status).

## Znane drobiazgi
- IMU MPU-6500 na I2C (Pi piny 1 3.3V, 3 SDA, 5 SCL, 6 GND, adres 0x68). NCS musi byc podpiety do 3.3 V, inaczej IMU nie pojawia sie na I2C. Luzny kabel IMU = smieciowy zyroskop w EKF = AMCL sie gubi (2026-11-11). Diagnoza: `i2cdetect -y 1`, w logu "Blad odczytu I2C". Po ponownym podlaczeniu zrestartowac wezel IMU (kalibracja zyroskopu, robot nieruchomo).
- W symulacji `max_angular_accel` powinno byc 2.5 (10.0 powodowalo telepanie przy przeciazonym PC); na prawdziwym robocie 10.0 jest OK. Sprawdz `grep max_angular_accel config/nav2_params*.yaml`.
- Telepanie przy obrocie w miejscu w sim bylo skutkiem przeciazenia PC (petla ~7,7 Hz), nie bledu parametrow.
- Pi nie ma RTC, czas z NTP.
