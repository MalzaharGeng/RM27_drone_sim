"""Materialize the candidate nested board in a run-local copy of the frozen world."""
import argparse
from pathlib import Path
from xml.etree import ElementTree as ET

# AprilTag 3 apriltag_to_image: tagCustom48h12 ID 5 and tag36h11 ID 0.
OUTER=("1101011011","1000000000","0011111100","0011000101","1011001101",
       "1010001101","0010111100","0011111101","1000000000","1110000010")
INNER=("1111111111","1000000001","1011010101","1001110101","1001100001",
       "1010100001","1001011001","1000010001","1000000001","1111111111")
# Each coordinate unit is 0.2 mm; code geometry is different from paper width.
OUTER_PITCH=90
INNER_PITCH=17
INNER_START=365
SIZE_SCALE=.0002
WIDTH=900
SURROUND=60


def rectangles():
    for row,line in enumerate(OUTER):
        for col,bit in enumerate(line):
            if (row,col) in {(4,4),(4,5),(5,4),(5,5)}:
                # Leave the hole black except where the insert lies. Split
                # the 180x180-unit hole into four 5-unit edge strips once.
                if (row,col)==(4,4):
                    yield 0,360,360,180,5
                    yield 0,360,535,180,5
                    yield 0,360,365,5,170
                    yield 0,535,365,5,170
                continue
            yield int(bit),col*OUTER_PITCH,row*OUTER_PITCH,OUTER_PITCH,OUTER_PITCH
    for row,line in enumerate(INNER):
        for col,bit in enumerate(line):
            yield int(bit),INNER_START+col*INNER_PITCH,INNER_START+row*INNER_PITCH,INNER_PITCH,INNER_PITCH
    yield 1,-SURROUND,-SURROUND,WIDTH+2*SURROUND,SURROUND
    yield 1,-SURROUND,WIDTH,WIDTH+2*SURROUND,SURROUND
    yield 1,-SURROUND,0,SURROUND,WIDTH
    yield 1,WIDTH,0,SURROUND,WIDTH


def write_mesh(path, shade):
    lines=["# Official AprilTag bitmaps; visual surface only","vn 0 0 1"]
    i=1
    for value,col,row,w,h in rectangles():
        if value!=shade:
            continue
        x0,x1=[(x-WIDTH/2)*SIZE_SCALE for x in (col,col+w)]
        y0,y1=[(WIDTH/2-y)*SIZE_SCALE for y in (row+h,row)]
        lines.extend(f"v {x:.7f} {y:.7f} 0" for x,y in ((x0,y0),(x1,y0),(x1,y1),(x0,y1)))
        lines.extend((f"f {i}//1 {i+1}//1 {i+2}//1",f"f {i}//1 {i+2}//1 {i+3}//1"))
        i+=4
    path.write_text("\n".join(lines)+"\n")


def make(source,run):
    base=ET.parse(source)
    link=base.find(".//link[@name='floor_tag_id0']")
    old=link.findall("visual")
    if len(old)!=2 or link.find("collision") is not None:
        raise ValueError("unexpected down Tag visuals")
    for shade,visual in enumerate(old):
        mesh=visual.find("geometry/mesh")
        path=run/f"nested_tag_{shade}.obj"
        write_mesh(path,shade)
        mesh.find("uri").text=path.as_uri()
        mesh.remove(mesh.find("scale"))
    base.write(run/"nested_world.sdf",encoding="utf-8",xml_declaration=True)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("source",type=Path)
    p.add_argument("run",type=Path)
    a=p.parse_args()
    make(a.source.resolve(),a.run.resolve())
