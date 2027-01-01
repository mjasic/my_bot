import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, ExecuteProcess, TimerAction, DeclareLaunchArgument, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    package_name = 'my_bot'
    pkg_share = get_package_share_directory(package_name)

    # =========================
    # WORLD ARG
    # =========================
    world_file = LaunchConfiguration('world')
    world_arg = DeclareLaunchArgument(
        'world',
        default_value=os.path.join(pkg_share, 'worlds', 'obstacles.world.sdf'),
        description='Gazebo world file'
    )

    # pozycja stacji z 3 tagow naraz (true) albo tylko ze srodkowego (false)
    tag_bundle_arg = DeclareLaunchArgument(
        'tag_bundle', default_value='true',
        description='Pozycja docka ze wszystkich tagow stacji'
    )

    # platforma na plecach robota (lezy na szynach windy w pozycji dolnej)
    platform_arg = DeclareLaunchArgument(
        'platform', default_value='true',
        description='Spawn platformy (models/platforma) na windzie robota'
    )

    # =========================
    # GAZEBO
    # =========================
    # headless:=true - sam serwer gz bez okna. Z gpu:=false renderuje przez GLX na biezacym ekranie
    # (wymaga DISPLAY) - EGL na Intel/nouveau gubil obiekty w gpu_lidar (45 zamiast 119 trafien).
    headless_arg = DeclareLaunchArgument(
        'headless', default_value='false',
        description='Gazebo bez GUI (tylko serwer)'
    )

    # gpu:=true (domyslnie) - laptop ma PRIME on-demand, bez tych zmiennych gz renderuje na Intel iGPU.
    # Dotyczy tylko procesu gz (kamera, gpu_lidar, okno). Wymaga sterownika nvidia (od 2026-12-28).
    gpu_arg = DeclareLaunchArgument(
        'gpu', default_value='true',
        description='Renderowanie Gazebo na karcie NVIDIA (PRIME offload)'
    )

    def gazebo_launch(context):
        headless = LaunchConfiguration('headless').perform(context).lower() in ('1', 'true')
        gpu = LaunchConfiguration('gpu').perform(context).lower() in ('1', 'true')
        args = '-r -s ' if headless else '-r '
        if gpu:
            # z NVIDIA renderowanie EGL jest poprawne (119 trafien lidaru jak w GUI), wiec headless
            # nie potrzebuje ekranu (DISPLAY) - dziala tez przez SSH
            if headless:
                args += '--headless-rendering '
            os.environ['__NV_PRIME_RENDER_OFFLOAD'] = '1'
            os.environ['__GLX_VENDOR_LIBRARY_NAME'] = 'nvidia'
            os.environ['__EGL_VENDOR_LIBRARY_FILENAMES'] = '/usr/share/glvnd/egl_vendor.d/10_nvidia.json'
        return [IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(
                    get_package_share_directory('ros_gz_sim'),
                    'launch',
                    'gz_sim.launch.py'
                )
            ),
            launch_arguments={
                'gz_args': [args, world_file]
            }.items()
        )]

    gazebo = OpaqueFunction(function=gazebo_launch)

    # rtf:=N - docelowe przyspieszenie czasu (1.0 = czas rzeczywisty, 0 = tak szybko jak sie da).
    # step:=S - krok fizyki [s], domyslnie 0.001. Gazebo robi ok. 2000 krokow/s niezaleznie od
    # karty (jeden watek fizyki), wiec maks. tempo ~ 2000 * step: 1 ms -> ok. 2x, 2 ms -> 3.9x,
    # 4 ms -> 7.7x (pomiar 2026-12-28, sama sim). Wiekszy krok = mniej dokladne kontakty.
    rtf_arg = DeclareLaunchArgument(
        'rtf', default_value='1.0',
        description='Przyspieszenie czasu symulacji (0 = bez limitu)'
    )
    step_arg = DeclareLaunchArgument(
        'step', default_value='0.001',
        description='Krok fizyki [s]'
    )

    def set_rtf(context):
        rtf = float(LaunchConfiguration('rtf').perform(context))
        step = float(LaunchConfiguration('step').perform(context))
        if rtf == 1.0 and step == 0.001:
            return []
        if rtf <= 0:
            rtf, rate = 1000.0, 0.0  # rate 0 = bez limitu (rtf 0 gz traktuje jako "bez zmian")
        else:
            rate = rtf / step
        return [ExecuteProcess(
            cmd=['gz', 'service', '-s', '/world/empty/set_physics',
                 '--reqtype', 'gz.msgs.Physics', '--reptype', 'gz.msgs.Boolean', '--timeout', '5000',
                 '--req', f'max_step_size: {step}, real_time_factor: {rtf}, '
                          f'real_time_update_rate: {rate}, '
                          # bez gravity gz zeruje grawitacje (pola nieustawione w wiadomosci = 0)
                          'gravity: {x: 0, y: 0, z: -9.8}'],
            output='screen'
        )]

    delayed_rtf = TimerAction(period=3.0, actions=[OpaqueFunction(function=set_rtf)])

    # =========================
    # ROBOT STATE PUBLISHER
    # =========================
    rsp = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_share, 'launch', 'rsp.launch.py')
        ),
        launch_arguments={'use_sim_time': 'true', 'sim_mode': 'true'}.items()
    )

    # =========================
    # JOYSTICK (TELEOP)
    # =========================
    joystick = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_share, 'launch', 'joystick.launch.py')
        )
    )

    # =========================
    # TWIST MUX
    # =========================
    twist_mux = Node(
        package='twist_mux',
        executable='twist_mux',
        parameters=[
            os.path.join(pkg_share, 'config', 'twist_mux.yaml')
        ],
        remappings=[
            ('cmd_vel_out', '/diff_cont/cmd_vel')
        ],
        output='screen'
    )

    # =========================
    # BRIDGE (ROS2 <-> GZ)
    # =========================
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/cmd_vel@geometry_msgs/msg/Twist@gz.msgs.Twist',
            '/tf@tf2_msgs/msg/TFMessage@gz.msgs.Pose_V',
            '/scan@sensor_msgs/msg/LaserScan@gz.msgs.LaserScan',
            '/world/empty/model/robot/joint_state@sensor_msgs/msg/JointState@gz.msgs.Model',
            '/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
        ],
        remappings=[
            ('/world/empty/model/robot/joint_state', '/joint_states')
        ],
        output='screen'
    )

    # =========================
    # IMAGE BRIDGE (GZ -> ROS image topic)
    # =========================
    image_bridge = Node(
        package='ros_gz_image',
        executable='image_bridge',
        arguments=['/camera/image_raw'],
        output='screen'
    )

    # =========================
    # APRILTAG NODE (sim — camera_node not needed, Gazebo publishes image+info)
    # =========================
    apriltag_node = Node(
        package='apriltag_ros',
        executable='apriltag_node',
        name='apriltag_node',
        parameters=[
            os.path.join(pkg_share, 'config', 'apriltag.yaml'),
            {'use_sim_time': True}
        ],
        remappings=[
            ('image_rect', '/camera/image_raw'),
            ('camera_info', '/camera/camera_info'),
        ],
        output='screen'
    )

    delayed_apriltag = TimerAction(
        period=8.0,
        actions=[apriltag_node]
    )

    # =========================
    # DETECTED DOCK POSE PUBLISHER
    # (bridges TF camera_link_optical -> dock_tag into detected_dock_pose
    #  topic, ktorego oczekuje SimpleChargingDock w docking_server)
    # =========================
    dock_pose_publisher = Node(
        package='my_bot',
        executable='detected_dock_pose_publisher.py',
        name='detected_dock_pose_publisher',
        parameters=[{
            'use_sim_time': True,
            'camera_frame': 'camera_link_optical',
            'tag_frame': 'dock_tag',
            'bundle': ParameterValue(LaunchConfiguration('tag_bundle'), value_type=bool),
        }],
        output='screen'
    )

    delayed_dock_pose_publisher = TimerAction(
        period=9.0,
        actions=[dock_pose_publisher]
    )

    # =========================
    # SPAWN ROBOT
    # =========================
    # osobne pliki dla kazdej instancji (rownolegle sim z roznym GZ_PARTITION)
    robot_tmp = f"/tmp/robot_{os.environ.get('GZ_PARTITION', 'default')}"

    spawn_robot = ExecuteProcess(
        cmd=[
            'bash',
            '-c',
            f'''
            xacro {pkg_share}/description/robot.urdf.xacro sim_mode:=true > {robot_tmp}.urdf &&
            gz sdf -p {robot_tmp}.urdf > {robot_tmp}.sdf &&
            gz service -s /world/empty/create \
              --reqtype gz.msgs.EntityFactory \
              --reptype gz.msgs.Boolean \
              --timeout 5000 \
              --req 'sdf_filename: "{robot_tmp}.sdf", name: "robot"'
            '''
        ],
        output='screen'
    )

    delayed_spawn = TimerAction(
        period=2.0,
        actions=[spawn_robot]
    )

    # =========================
    # SPAWN PLATFORMY - na szynach windy (wierzch 0.1362 w pozycji dolnej,
    # wierzcholek rowka plozy 0.011 nad jej spodem), 3 mm zapasu na opadniecie
    # =========================
    spawn_platform = ExecuteProcess(
        cmd=[
            'bash',
            '-c',
            f'''
            gz service -s /world/empty/create \
              --reqtype gz.msgs.EntityFactory \
              --reptype gz.msgs.Boolean \
              --timeout 5000 \
              --req 'sdf_filename: "{pkg_share}/models/platforma/model.sdf", name: "platforma", pose: {{position: {{x: 0.0, y: 0.0, z: 0.128}}}}'
            '''
        ],
        output='screen',
        condition=IfCondition(LaunchConfiguration('platform'))
    )

    delayed_spawn_platform = TimerAction(
        period=4.0,
        actions=[spawn_platform]
    )

    # =========================
    # CONTROLLER SPAWNERS
    # =========================
    diff_drive_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['diff_cont', '--controller-ros-args', '-r /diff_cont/odom:=/odom']
    )

    joint_broad_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_broad'],
    )

    lift_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['lift_cont'],
    )

    delayed_controllers = TimerAction(
        period=5.0,
        actions=[diff_drive_spawner, joint_broad_spawner, lift_spawner]
    )

    # =========================
    # WINDA - pad (krzyzak, os 7) -> /lift_cmd -> lift_sim -> lift_cont
    # =========================
    lift_joy = Node(
        package='my_bot',
        executable='lift_joy.py',
        name='lift_joy',
        output='screen'
    )

    lift_sim = Node(
        package='my_bot',
        executable='lift_sim.py',
        name='lift_sim',
        output='screen'
    )

    return LaunchDescription([
        world_arg,
        platform_arg,
        tag_bundle_arg,
        headless_arg,
        gpu_arg,
        rtf_arg,
        step_arg,
        gazebo,
        delayed_rtf,
        rsp,
        joystick,
        bridge,
        image_bridge,
        delayed_spawn,
        delayed_spawn_platform,
        delayed_controllers,
        lift_joy,
        lift_sim,
        delayed_apriltag,
        delayed_dock_pose_publisher
    ])