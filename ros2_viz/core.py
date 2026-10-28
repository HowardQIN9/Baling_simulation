"""ROS-independent rigid transforms and marker geometry (quaternions xyzw)."""
import math

IDENTITY = (0., 0., 0., 0., 0., 0., 1.)


def multiply(a, b):
    x, y, z, w = a
    X, Y, Z, W = b
    return (w*X+x*W+y*Z-z*Y, w*Y-x*Z+y*W+z*X,
            w*Z+x*Y-y*X+z*W, w*W-x*X-y*Y-z*Z)


def rotate(q, v):
    return multiply(multiply(q, (*v, 0.)), (-q[0], -q[1], -q[2], q[3]))[:3]


def compose(a, b):
    r = rotate(a[3:], b[:3])
    return (*[a[i]+r[i] for i in range(3)], *multiply(a[3:], b[3:]))


def inverse(a):
    q = (-a[3], -a[4], -a[5], a[6])
    return (*rotate(q, [-x for x in a[:3]]), *q)


def relative(parent, child):
    return compose(inverse(parent), child)


def pose_tuple(p):
    return (p.position.x, p.position.y, p.position.z,
            p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w)


def box_edges(size):
    corners = [(x*size[0]/2, y*size[1]/2, z*size[2]/2)
               for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)]
    return [corners[i] for a in range(8) for b in range(a+1, 8)
            if (a ^ b) in (1, 2, 4) for i in (a, b)]


def finite_pose(p):
    return len(p) == 7 and all(math.isfinite(x) for x in p) and abs(sum(x*x for x in p[3:])-1) < 1e-4
