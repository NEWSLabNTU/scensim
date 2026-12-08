"""Write straight.xodr: one straight road, 1000 m, a 3.5 m driving lane each way (OpenDRIVE 1.6).
Tutorial 12's road for esmini; written here, nothing copied from esmini's resources.

    python3 make_road.py        # rewrites straight.xodr beside this script
"""
from pathlib import Path

LENGTH = 1000.0
LANE_WIDTH = 3.5


def lane(i):
    return (f'          <lane id="{i}" type="driving" level="false"><link/>'
            f'<width sOffset="0.0" a="{LANE_WIDTH}" b="0" c="0" d="0"/></lane>\n')


def xodr():
    return (
        '<?xml version="1.0" encoding="UTF-8"?>\n'
        '<OpenDRIVE>\n'
        '  <header revMajor="1" revMinor="6" name="straight" version="1"/>\n'
        f'  <road name="straight" length="{LENGTH}" id="1" junction="-1">\n'
        '    <link/>\n'
        '    <planView>\n'
        f'      <geometry s="0.0" x="0.0" y="0.0" hdg="0.0" length="{LENGTH}"><line/></geometry>\n'
        '    </planView>\n'
        '    <lanes>\n'
        '      <laneSection s="0.0">\n'
        '        <left>\n' + lane(1) + '        </left>\n'
        '        <center><lane id="0" type="none" level="false"><link/></lane></center>\n'
        '        <right>\n' + lane(-1) + '        </right>\n'
        '      </laneSection>\n'
        '    </lanes>\n'
        '  </road>\n'
        '</OpenDRIVE>\n')


if __name__ == "__main__":
    out = Path(__file__).resolve().with_name("straight.xodr")
    out.write_text(xodr())
    print(out)
