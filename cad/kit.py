"""Small helpers on top of CadQuery so that the part files stay short."""
import math
import cadquery as cq

V = cq.Vector


def box(x0, x1, y0, y1, z0, z1):
    return cq.Solid.makeBox(x1 - x0, y1 - y0, z1 - z0, V(x0, y0, z0))


_AX = {'x': V(1, 0, 0), 'y': V(0, 1, 0), 'z': V(0, 0, 1)}


def cyl(d, p, h, axis='z'):
    """Cylinder of diameter d, start point p, length h (may be negative) along axis."""
    a = _AX[axis] if isinstance(axis, str) else V(*axis)
    p = V(*p)
    if h < 0:
        p, h = p + a * h, -h
    return cq.Solid.makeCylinder(d / 2, h, p, a)


def cone(d1, d2, p, h, axis='z'):
    a = _AX[axis] if isinstance(axis, str) else V(*axis)
    return cq.Solid.makeCone(d1 / 2, d2 / 2, h, V(*p), a)


def poly(pts, z0, h, plane='XY'):
    """Extruded polygon. plane XY -> along z, 'XZ' -> pts are (x, z) and extrusion runs along +y."""
    if plane == 'XY':
        w = cq.Wire.makePolygon([V(x, y, z0) for x, y in pts], close=True)
        return cq.Solid.extrudeLinear(w, [], V(0, 0, h))
    if plane == 'XZ':
        w = cq.Wire.makePolygon([V(x, z0, y) for x, y in pts], close=True)
        return cq.Solid.extrudeLinear(w, [], V(0, h, 0))
    if plane == 'YZ':
        w = cq.Wire.makePolygon([V(z0, x, y) for x, y in pts], close=True)
        return cq.Solid.extrudeLinear(w, [], V(h, 0, 0))
    raise ValueError(plane)


def rpoly(pts, r, z0, h):
    """Polygon extruded along z with rounded vertical edges."""
    s = cq.Workplane('XY', origin=(0, 0, z0)).polyline([tuple(p) for p in pts]).close().extrude(h)
    return s.edges('|Z').fillet(r).val()


def hexa(af, p, h, axis='z', rot=0.0):
    """Hexagonal prism, af = across flats. rot = 0 puts a corner on the first in-plane axis."""
    r = af / 2 / math.cos(math.pi / 6)
    pts = [(r * math.cos(math.radians(60 * k + rot)), r * math.sin(math.radians(60 * k + rot))) for k in range(6)]
    s = poly(pts, 0, abs(h))
    if h < 0:
        s = s.translate(V(0, 0, h))
    if axis == 'x':
        s = s.rotate(V(0, 0, 0), V(0, 1, 0), 90)
    elif axis == 'y':
        s = s.rotate(V(0, 0, 0), V(1, 0, 0), -90)
    return s.translate(V(*p))


def ring(od, id_, p, h, axis='z'):
    return cyl(od, p, h, axis).cut(cyl(id_, p, h, axis))


def csk(d, dh, p, h, axis='z', sign=-1):
    """Countersunk hole: cylinder d of length h plus a 90 degree head cone at p.
    sign -1: the hole runs in the negative axis direction from p."""
    a = _AX[axis]
    body = cyl(d, p, sign * h, axis)
    head = cone(dh, d, p, (dh - d) / 2, (a * sign).toTuple())
    return body.fuse(head)


def fuse(*s):
    r = s[0]
    if len(s) > 1:
        r = r.fuse(*s[1:])
    return r.clean()


def cut(a, *tools):
    tools = [t for t in tools if t is not None]
    return a.cut(*tools) if tools else a


def polar(r, deg):
    t = math.radians(deg)
    return r * math.cos(t), r * math.sin(t)


def one(shape):
    """Return a single solid; fail loudly if a boolean left loose pieces behind."""
    sol = shape.Solids()
    if len(sol) != 1:
        vols = sorted((s.Volume() for s in sol), reverse=True)
        raise RuntimeError('expected one solid, got %d: %s' % (len(sol), [round(v, 2) for v in vols[:6]]))
    return sol[0]


def loc(origin=(0, 0, 0), x=(1, 0, 0), z=(0, 0, 1)):
    """Placement: local x -> x, local z -> z."""
    return cq.Location(cq.Plane(origin=origin, xDir=x, normal=z))
