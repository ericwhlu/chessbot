"""Insert the board and loose pieces into an existing Gazebo Sim world."""
import argparse
import math
from pathlib import Path
import subprocess
import tempfile
import xml.etree.ElementTree as ET

root = Path(__file__).resolve().parent
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--world", required=True, help="Name of the running course Gazebo world")
parser.add_argument("--base", nargs=4, type=float, metavar=("X", "Y", "Z", "YAW"), default=(0,0,0,0),
                    help="Pose of base_link in Gazebo world (meters, radians), assuming upright mounting")
args = parser.parse_args()
bx, by, bz, yaw = args.base
with tempfile.TemporaryDirectory() as tmp:
    for model in ET.parse(root / "chessboard_v4.sdf").findall("./world/model"):
        x,y,z,r,p,h = map(float,model.findtext("pose").split())
        model.remove(model.find("pose"))
        for uri in model.iter("uri"):
            uri.text = (root / "models" / uri.text.removeprefix("model://")).as_uri()
        sdf = ET.Element("sdf",version="1.9")
        sdf.append(model)
        path = Path(tmp) / (model.get("name") + ".sdf")
        ET.ElementTree(sdf).write(path, encoding="utf-8",xml_declaration=True)
        subprocess.run(["ros2","run","ros_gz_sim","create","-world",args.world,"-file",str(path),
                        "-name",model.get("name"),"-x",str(bx+x*math.cos(yaw)-y*math.sin(yaw)),
                        "-y",str(by+x*math.sin(yaw)+y*math.cos(yaw)),"-z",str(bz+z),
                        "-R",str(r),"-P",str(p),"-Y",str(h+yaw)],check=True)
