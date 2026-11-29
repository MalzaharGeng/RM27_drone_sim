"""ENU Tag displacements projected into the PX4 local horizontal frame."""
import math


def local_pad_position(tag, x, y, heading):
    east, north = (p-o for p,o in zip(tag["xyz"][:2],tag["origin"][:2]))
    c,s = math.cos(tag["yaw"]),math.sin(tag["yaw"])
    fore,right = c*east+s*north, s*east-c*north
    c,s = math.cos(heading),math.sin(heading)
    return x-(c*fore-s*right), y-(s*fore+c*right)


def forward_line_radius(pad, position, yaw, length=5.):
    # A straight segment is inside a disc if both ends are inside it.
    u = (position[0]+length*math.cos(yaw),position[1]+length*math.sin(yaw))
    return max(math.dist(position,pad),math.dist(u,pad))
