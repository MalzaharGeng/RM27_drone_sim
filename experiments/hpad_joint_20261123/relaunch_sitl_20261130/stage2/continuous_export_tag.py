"""Export the same approved pattern used to generate the Gazebo meshes."""
import argparse
from pathlib import Path

from continuous_nested_world import WIDTH, SURROUND, SIZE_SCALE, rectangles


def svg():
    size=WIDTH+2*SURROUND
    mm=size*SIZE_SCALE*1000
    result=[f'<svg xmlns="http://www.w3.org/2000/svg" width="{mm:g}mm" height="{mm:g}mm" '
            f'viewBox="0 0 {size} {size}" shape-rendering="crispEdges">',
            '<title>RM27 nested AprilTag: tagCustom48h12 ID 5 + tag36h11 ID 0</title>']
    for shade,x,y,w,h in rectangles():
        color="white" if shade else "black"
        result.append(f'<rect x="{x+SURROUND}" y="{y+SURROUND}" width="{w}" height="{h}" fill="{color}"/>')
    return "\n".join([*result,"</svg>",""])


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("output",type=Path)
    a=p.parse_args()
    with a.output.open("x") as f:
        f.write(svg())
