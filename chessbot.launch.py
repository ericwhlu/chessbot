"""Run python3 chessbot.launch.py from a graphical Linux VM with Docker."""
import os
from pathlib import Path
import subprocess
import sys
import time
import tempfile
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parent
COURSE_IMAGE = "gitlab-registry.oit.duke.edu/introtorobotics/mems-robotics-toolkit:kinova-jazzy-latest"
WORLD = "chessboard_v4"


def prepare_world(target):
    tree = ET.parse(ROOT / "chessboard_v4.sdf")
    world = tree.find("world")
    board = world.find("model[@name='chessboard_v4']")
    link = board.find("link")
    pieces = [m for m in world.findall("model") if m is not board]
    if len(pieces) != 32:
        raise ValueError("Expected the v4 board and 32 individual pieces.")
    for m in pieces:
        name = m.get("name")
        rank = int(name[-1])
        x, y, z, *_ = map(float, m.findtext("pose").split())
        if abs(x - (.48 - (rank - .5) * .04)) > .0001 or abs(z + .0458) > .0001:
            raise ValueError(f"{name} no longer matches the Fusion layout")
        color = ".86 .8 .69 1" if rank in (1, 2) else ".17 .19 .21 1"
        for mat in m.findall(".//visual/material"):
            mat.find("diffuse").text = mat.find("ambient").text = color
        for uri in m.iter("uri"):
            path = ROOT / "models/chessbot/meshes/v4" / Path(uri.text).name
            if not path.is_file():
                raise FileNotFoundError(path)
            uri.text = path.as_uri()

    # The launch uses the arm mounting face for world Z=0.
    # These two boxes are preview supports, dimensioned to meet the CAD surfaces.
    for name, pose, size, color in [
        ("preview_bench", "-.13 0 -.1271", ".62 .52 .2492", ".42 .43 .44 1"),
        ("preview_base_spacer", "-.32 0 .0229", ".12 .12 .0508", ".13 .13 .14 1"),
    ]:
        for kind in ("visual", "collision"):
            if link.find(f"{kind}[@name='{name}']") is not None:
                continue
            obj = ET.SubElement(link, kind, name=name)
            ET.SubElement(obj, "pose").text = pose + " 0 0 0"
            box = ET.SubElement(ET.SubElement(obj, "geometry"), "box")
            ET.SubElement(box, "size").text = size
            if kind == "visual":
                mat = ET.SubElement(obj, "material")
                for key in ("ambient", "diffuse"):
                    ET.SubElement(mat, key).text = color

    tree.write(target, encoding="utf-8", xml_declaration=True)


def set_user_view():
    # CameraTracking advertises this service when the GUI camera is available.
    for _ in range(30):
        response = subprocess.run([
            "gz", "service", "-s", "/gui/move_to/pose", "--reqtype", "gz.msgs.GUICamera",
            "--reptype", "gz.msgs.Boolean", "--timeout", "1000", "--req",
            "pose: {position: {x: 1.09 y: 0 z: 0.70} orientation: {x: -0.361615 y: 0 z: 0.932327 w: 0}}"
        ], capture_output=True, text=True)
        if "data: true" in response.stdout:
            return
        time.sleep(1)
    print("Automatic camera positioning unavailable. Use Entity Tree > chessboard_v4 > Move to.",
          flush=True)


def generate_launch_description():
    from ament_index_python.packages import get_package_share_directory
    from launch import LaunchDescription
    from launch.actions import ExecuteProcess, RegisterEventHandler, EmitEvent
    from launch.event_handlers import OnProcessExit
    from launch.events import Shutdown
    from launch_ros.actions import Node
    from launch_ros.parameter_descriptions import ParameterValue
    from moveit_configs_utils import MoveItConfigsBuilder

    world_file = Path(tempfile.gettempdir()) / "chessbot-course-world.sdf"
    prepare_world(world_file)
    share = Path(get_package_share_directory("kortex_description"))
    config = share / "arms/gen3_lite/6dof/config/ros2_controllers.yaml"
    description = subprocess.check_output([
        "xacro", str(share / "robots/kinova.urdf.xacro"), "name:=gen3_lite_gen3_lite_2f", "gripper_joint_name:=right_finger_bottom_joint",
        "arm:=gen3_lite", "dof:=6", "gripper:=gen3_lite_2f", "sim_gazebo:=true",
        "vision:=false", "simulation_controllers:=" + str(config)
    ], text=True)
    moveit_package = "kinova_gen3_lite_moveit_config"
    planning = (MoveItConfigsBuilder("gen3_lite_gen3_lite_2f", package_name=moveit_package)
                .robot_description_semantic(file_path="config/gen3_lite.srdf")
                .trajectory_execution(file_path="config/moveit_controllers.yaml")
                .planning_pipelines(pipelines=["ompl"])
                .to_moveit_configs())
    planning.robot_description = {"robot_description": ParameterValue(description, value_type=str)}
    move_group = Node(package="moveit_ros_move_group", executable="move_group", output="screen",
                      parameters=[planning.to_dict(), {"use_sim_time": True,
                          "allow_trajectory_execution": True, "publish_robot_description_semantic": True,
                          "moveit_controller_manager": "moveit_simple_controller_manager/MoveItSimpleControllerManager"}])
    rviz_config = Path(get_package_share_directory(moveit_package)) / "config/moveit.rviz"
    rviz = Node(package="rviz2", executable="rviz2", arguments=["-d", str(rviz_config)],
                parameters=[planning.robot_description, planning.robot_description_semantic,
                            planning.robot_description_kinematics, planning.planning_pipelines,
                            planning.joint_limits, {"use_sim_time": True}])
    # Gazebo resolves ROS package meshes through their share directories.
    shares = [str(Path(p) / "share") for p in os.environ["AMENT_PREFIX_PATH"].split(":") if p]
    shares.append(os.environ.get("GZ_SIM_RESOURCE_PATH", ""))
    os.environ["GZ_SIM_RESOURCE_PATH"] = os.pathsep.join(filter(None, shares))
    server = ExecuteProcess(cmd=["gz", "sim", "-r", "-s", str(world_file), "--physics-engine",
                                 "gz-physics-bullet-featherstone-plugin"], output="screen")
    gui = ExecuteProcess(cmd=["gz", "sim", "-g", "-v", "4", "--render-engine", "ogre"], output="screen")
    def close_with(proc):
        return RegisterEventHandler(OnProcessExit(target_action=proc,
            on_exit=[EmitEvent(event=Shutdown(reason="Gazebo closed"))]))
    publisher = Node(package="robot_state_publisher", executable="robot_state_publisher",
                     parameters=[{**planning.robot_description, "use_sim_time": True}])
    arm = Node(package="ros_gz_sim", executable="create", output="screen",
               arguments=["-world", WORLD, "-name", "gen3", "-topic", "/robot_description"])
    camera = ExecuteProcess(cmd=[sys.executable, str(ROOT / "chessbot.launch.py"), "--set-view"],
                            output="screen")
    def start_viewer(event, context):
        if event.returncode != 0:
            return [EmitEvent(event=Shutdown(reason="Failed to spawn the Gen3 Lite"))]
        return [gui, camera]
    on_arm_created = RegisterEventHandler(OnProcessExit(target_action=arm, on_exit=start_viewer))
    world_clock = f"/world/{WORLD}/clock"
    bridge = Node(package="ros_gz_bridge", executable="parameter_bridge",
                  arguments=[world_clock + "@rosgraph_msgs/msg/Clock[gz.msgs.Clock"],
                  remappings=[(world_clock, "/clock")])
    controllers = Node(package="controller_manager", executable="spawner", output="screen",
                       arguments=["joint_state_broadcaster", "joint_trajectory_controller",
                                  "gen3_lite_2f_gripper_controller", "--controller-manager-timeout", "120"])
    return LaunchDescription([close_with(server), close_with(gui), on_arm_created, server, publisher,
                              arm, bridge, controllers, move_group, rviz])


def run_from_vm():
    display = os.environ.get("DISPLAY")
    if not display:
        raise SystemExit("Open a terminal in the VM graphical desktop, then run this command again.")
    image = os.environ.get("CHESSBOT_IMAGE")
    if not image:
        cached = subprocess.check_output(["docker", "image", "ls", "--format",
                                          "{{.Repository}}:{{.Tag}}"], text=True).splitlines()
        image = next((s for s in cached if ":kinova-jazzy" in s), COURSE_IMAGE)
    with tempfile.TemporaryDirectory() as temp:
        # Give this container the current desktop X11 cookie using a wildcard family.
        cookie = subprocess.check_output(["xauth", "nlist", display], text=True)
        auth = Path(temp) / "xauth"
        auth.touch(mode=0o600)
        opts = []
        if cookie.strip():
            records = "".join("ffff" + row[4:] + "\n" for row in cookie.splitlines() if row.strip())
            subprocess.run(["xauth", "-f", str(auth), "nmerge", "-"], input=records, text=True, check=True)
            opts = ["-v", f"{auth}:/tmp/chessbot.xauth:ro", "-e", "XAUTHORITY=/tmp/chessbot.xauth"]
        else:
            acl = subprocess.check_output(["xhost"], text=True)
            if "SI:localuser:root" not in acl and "access control disabled" not in acl:
                subprocess.run(["xhost", "+SI:localuser:root"], check=True)
                import atexit
                atexit.register(subprocess.run, ["xhost", "-SI:localuser:root"])
        cmd = ["docker", "run", "--rm", "--init", "--name", "chessbot-sim", "-i", "-e", f"DISPLAY={display}",
               "-e", "ROS_DOMAIN_ID=42", "-e", "ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST",
               "-e", "GZ_PARTITION=chessbot_course_sim", "-e", "LIBGL_ALWAYS_SOFTWARE=1", "-e", "QT_X11_NO_MITSHM=1",
               "-v", "/tmp/.X11-unix:/tmp/.X11-unix", *opts, "-v", f"{ROOT}:/chessbot:ro",
               "-w", "/chessbot", image, "bash", "-lc",
               "source /opt/ros/jazzy/setup.bash && exec ros2 launch /chessbot/chessbot.launch.py"]
        subprocess.run(cmd, check=True)


if __name__ == "__main__":
    try:
        if sys.argv[1:] == ["--set-view"]:
            set_user_view()
        else:
            run_from_vm()
    except KeyboardInterrupt:
        raise SystemExit(130) from None
