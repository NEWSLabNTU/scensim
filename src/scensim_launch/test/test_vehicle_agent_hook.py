"""#130: the vehicle side names no project's nodes. The conflict-zone protocol (czp) moved to its
own repository (NEWSLabNTU/2026-coop-czp, private) and starts through the generic hook every
project has, `user_launch`: a launch file of its own, included beside the vehicle agent with
map_path and use_sim_time (its other arguments reach it as launch configurations)."""
import xml.etree.ElementTree as ET
from pathlib import Path

PKG = Path(__file__).resolve().parents[1]
LAUNCH = PKG / "launch" / "vehicle_agent.launch.xml"


def test_the_vehicle_side_starts_no_project_node():
    root = ET.parse(LAUNCH).getroot()
    assert [n.get("pkg") for n in root.iter("node")] == ["scensim_agent", "scensim_agent"]
    assert not [a.get("name") for a in root.findall("arg")
                if a.get("name").startswith("interaction_strategy")]


def test_user_launch_is_the_hook():
    root = ET.parse(LAUNCH).getroot()
    assert {a.get("name"): a.get("default") for a in root.findall("arg")}["user_launch"] == ""
    inc = [i for g in root.findall("group") for i in g.findall("include")]
    assert [i.get("file") for i in inc] == ["$(var user_launch)"]
    assert {a.get("name") for a in inc[0].findall("arg")} == {"map_path", "use_sim_time"}


def test_scensim_launch_does_not_depend_on_czp():
    deps = [e.text for e in ET.parse(PKG / "package.xml").getroot()
            if e.tag.endswith("depend")]
    assert "czp" not in deps and "coop_pilots" not in deps
