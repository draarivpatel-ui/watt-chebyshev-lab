"""Embedded zero-dependency mesh kernel for WattChebyshevLab.

All geometry uses millimetres.  The planar triangulator is a compact Python
adaptation of the ear-slicing method popularized by the ISC-licensed mapbox
earcut library; it is embedded here so the CAD generator remains a standard
library-only, local-only tool.  The shapes fed to it are clean oriented loops:
outer contours counter-clockwise and holes clockwise.
"""

import math
import struct

TAU = math.tau if hasattr(math, 'tau') else math.pi * 2.0

# Shared print/pivot dimensions.  The pin/bore radial gap is 0.32 mm, slightly
# stricter than the 0.30 mm minimum FDM clearance audited for the kit.
PIN_SHAFT_RADIUS_MM = 2.5
PIN_NOMINAL_DIAMETER_MM = 2.0 * PIN_SHAFT_RADIUS_MM
PIN_RADIAL_CLEARANCE_MM = 0.32
PIN_DIAMETRAL_CLEARANCE_MM = 2.0 * PIN_RADIAL_CLEARANCE_MM
IDEAL_BORE_RADIUS_MM = PIN_SHAFT_RADIUS_MM + PIN_RADIAL_CLEARANCE_MM
IDEAL_BORE_DIAMETER_MM = 2.0 * IDEAL_BORE_RADIUS_MM
BORE_SEGMENTS = 64
INSCRIBED_BORE_COMPENSATION = 1.0 / math.cos(math.pi / BORE_SEGMENTS)
BORE_POLYGON_RADIUS_MM = IDEAL_BORE_RADIUS_MM * INSCRIBED_BORE_COMPENSATION
SNAP_RIDGE_RADIAL_INTERFERENCE_MM = 0.20
SNAP_RIDGE_RADIUS_MM = IDEAL_BORE_RADIUS_MM + SNAP_RIDGE_RADIAL_INTERFERENCE_MM
PIN_FLANGE_RADIUS_MM = 3.8
PIN_RELIEF_RADIUS_MM = 1.2
PIN_SLOT_WIDTH_DEG = 40.0
PIN_FINGER_WIDTH_DEG = 90.0 - PIN_SLOT_WIDTH_DEG
PIN_ANGULAR_SEGMENTS = 72

LINK_THICKNESS_MM = 3.0
LINK_BOSS_RADIUS_MM = 6.5
LINK_CAP_SEGMENTS = 32

def signed_area(points):
    total = 0.0
    for index, point in enumerate(points):
        following = points[(index + 1) % len(points)]
        total += point[0] * following[1] - following[0] * point[1]
    return total * 0.5

def subtract3(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def cross3(a, b):
    return (
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    )


def normal_for(a, b, c):
    normal = cross3(subtract3(b, a), subtract3(c, a))
    length = math.sqrt(normal[0] * normal[0] + normal[1] * normal[1] + normal[2] * normal[2])
    if length <= 0.0:
        raise ValueError('zero-length triangle normal')
    return (normal[0] / length, normal[1] / length, normal[2] / length)



# The planar triangulator below is a compact adaptation of the ear slicing
# method popularized by the ISC-licensed mapbox earcut library.  It is included
# here so the generator remains self-contained and uses only the Python standard
# library.  The input loops produced above are clean, non-intersecting, and
# oriented: outer CCW, holes clockwise.
class TriNode(object):
    __slots__ = ('index', 'x', 'y', 'prev', 'next', 'steiner')

    def __init__(self, index, x, y):
        self.index = index
        self.x = x
        self.y = y
        self.prev = None
        self.next = None
        self.steiner = False


def insert_node(index, x, y, last):
    node = TriNode(index, x, y)
    if last is None:
        node.prev = node
        node.next = node
    else:
        node.next = last.next
        node.prev = last
        last.next.prev = node
        last.next = node
    return node


def remove_node(node):
    node.next.prev = node.prev
    node.prev.next = node.next


def linked_ring(points, start, end):
    if end - start < 3:
        return None
    last = None
    # Loops are authored in the required orientation already: the outer plate
    # boundary is CCW and pivot bore loops are clockwise.  Preserve that ordering.
    for index in range(start, end):
        point = points[index]
        last = insert_node(index, point[0], point[1], last)
    if last is not None and same_node_point(last, last.next):
        remove_node(last)
        last = last.next
    return last


def ear_area(p, q, r):
    # Negative for a counter-clockwise triangle; this is the orientation
    # convention used by the ear slicing recurrence below.
    return (q.y - p.y) * (r.x - q.x) - (q.x - p.x) * (r.y - q.y)


def same_node_point(a, b):
    return a.x == b.x and a.y == b.y


def filter_points(start, end=None):
    if start is None:
        return start
    if end is None:
        end = start
    node = start
    again = True
    while again or node != end:
        again = False
        if (not node.steiner and (same_node_point(node, node.next) or ear_area(node.prev, node, node.next) == 0.0)):
            remove_node(node)
            node = end = node.prev
            if node == node.next:
                return None
            again = True
        else:
            node = node.next
    return end


def point_in_ear_triangle(ax, ay, bx, by, cx, cy, px, py):
    return (
        (cx - px) * (ay - py) - (ax - px) * (cy - py) >= 0.0
        and (ax - px) * (by - py) - (bx - px) * (ay - py) >= 0.0
        and (bx - px) * (cy - py) - (cx - px) * (by - py) >= 0.0
    )


def is_ear(node):
    a = node.prev
    b = node
    c = node.next
    if ear_area(a, b, c) >= 0.0:
        return False
    scan = node.next.next
    while scan != node.prev:
        if (point_in_ear_triangle(a.x, a.y, b.x, b.y, c.x, c.y, scan.x, scan.y)
                and ear_area(scan.prev, scan, scan.next) >= 0.0):
            return False
        scan = scan.next
    return True


def earcut_linked(start, triangles, pass_number=0):
    if start is None:
        return
    ear = start
    stop = ear
    while ear.prev != ear.next:
        previous = ear.prev
        following = ear.next
        if is_ear(ear):
            triangles.append((previous.index, ear.index, following.index))
            remove_node(ear)
            ear = following.next
            stop = following.next
            continue
        ear = following
        if ear == stop:
            if pass_number == 0:
                earcut_linked(filter_points(ear), triangles, 1)
            elif pass_number == 1:
                ear = cure_local_intersections(ear, triangles)
                earcut_linked(ear, triangles, 2)
            elif pass_number == 2:
                split_earcut(ear, triangles)
            break


def segments_intersect(p1, q1, p2, q2):
    if (same_node_point(p1, q1) and same_node_point(p2, q2)) or (same_node_point(p1, q2) and same_node_point(p2, q1)):
        return True
    return ((ear_area(p1, q1, p2) > 0.0) != (ear_area(p1, q1, q2) > 0.0)
            and (ear_area(p2, q2, p1) > 0.0) != (ear_area(p2, q2, q1) > 0.0))


def locally_inside(a, b):
    if ear_area(a.prev, a, a.next) < 0.0:
        return ear_area(a, b, a.next) >= 0.0 and ear_area(a, a.prev, b) >= 0.0
    return ear_area(a, b, a.prev) < 0.0 or ear_area(a, a.next, b) < 0.0


def cure_local_intersections(start, triangles):
    node = start
    first = True
    while first or node != start:
        first = False
        a = node.prev
        b = node.next.next
        if (not same_node_point(a, b) and segments_intersect(a, node, node.next, b)
                and locally_inside(a, b) and locally_inside(b, a)):
            triangles.append((a.index, node.index, b.index))
            remove_node(node)
            remove_node(node.next)
            node = start = b
        node = node.next
    return node


def intersects_polygon(a, b):
    node = a
    first = True
    while first or node != a:
        first = False
        if (node.index != a.index and node.next.index != a.index
                and node.index != b.index and node.next.index != b.index
                and segments_intersect(node, node.next, a, b)):
            return True
        node = node.next
    return False


def middle_inside(a, b):
    node = a
    first = True
    inside = False
    px = (a.x + b.x) * 0.5
    py = (a.y + b.y) * 0.5
    while first or node != a:
        first = False
        if ((node.y > py) != (node.next.y > py)
                and px < (node.next.x - node.x) * (py - node.y) / (node.next.y - node.y) + node.x):
            inside = not inside
        node = node.next
    return inside


def valid_diagonal(a, b):
    return (a.next.index != b.index and a.prev.index != b.index
            and not intersects_polygon(a, b)
            and locally_inside(a, b) and locally_inside(b, a) and middle_inside(a, b))


def split_polygon(a, b):
    a2 = TriNode(a.index, a.x, a.y)
    b2 = TriNode(b.index, b.x, b.y)
    an = a.next
    bp = b.prev
    a.next = b
    b.prev = a
    a2.next = an
    an.prev = a2
    b2.next = a2
    a2.prev = b2
    bp.next = b2
    b2.prev = bp
    return b2


def split_earcut(start, triangles):
    a = start
    first_a = True
    while first_a or a != start:
        first_a = False
        b = a.next.next
        while b != a.prev:
            if a.index != b.index and valid_diagonal(a, b):
                c = split_polygon(a, b)
                a = filter_points(a, a.next)
                c = filter_points(c, c.next)
                earcut_linked(a, triangles)
                earcut_linked(c, triangles)
                return
            b = b.next
        a = a.next


def leftmost_node(start):
    node = start
    leftmost = start
    first = True
    while first or node != start:
        first = False
        if node.x < leftmost.x:
            leftmost = node
        node = node.next
    return leftmost


def find_hole_bridge(hole, outer_node):
    node = outer_node
    first = True
    hx = hole.x
    hy = hole.y
    qx = -float('inf')
    bridge = None
    while first or node != outer_node:
        first = False
        if hy <= node.y and hy >= node.next.y and node.next.y - node.y != 0.0:
            x = node.x + (hy - node.y) * (node.next.x - node.x) / (node.next.y - node.y)
            if x <= hx and x > qx:
                qx = x
                if x == hx:
                    if hy == node.y:
                        return node
                    if hy == node.next.y:
                        return node.next
                bridge = node if node.x < node.next.x else node.next
        node = node.next

    if bridge is None:
        return None
    if hx == qx:
        return bridge.prev

    stop = bridge
    mx = bridge.x
    my = bridge.y
    tangent_min = float('inf')
    node = bridge.next
    while node != stop:
        hx_or_qx = hx if hy < my else qx
        qx_or_hx = qx if hy < my else hx
        if (hx >= node.x and node.x >= mx
                and point_in_ear_triangle(hx_or_qx, hy, mx, my, qx_or_hx, hy, node.x, node.y)):
            tangent = abs(hy - node.y) / (hx - node.x)
            if (tangent < tangent_min or (tangent == tangent_min and node.x > bridge.x)) and locally_inside(node, hole):
                bridge = node
                tangent_min = tangent
        node = node.next
    return bridge


def eliminate_hole(hole, outer_node):
    bridge = find_hole_bridge(hole, outer_node)
    if bridge is not None:
        linked = split_polygon(bridge, hole)
        filter_points(linked, linked.next)


def eliminate_holes(points, hole_indices, outer_node):
    queue = []
    for position, start in enumerate(hole_indices):
        end = hole_indices[position + 1] if position + 1 < len(hole_indices) else len(points)
        hole_ring = linked_ring(points, start, end)
        if hole_ring == hole_ring.next:
            hole_ring.steiner = True
        queue.append(leftmost_node(hole_ring))
    queue.sort(key=lambda node: node.x)
    for hole in queue:
        eliminate_hole(hole, outer_node)
        outer_node = filter_points(outer_node, outer_node.next)
    return outer_node


def triangulate_face_with_holes(outer, holes):
    """Triangulate the oriented planar face without artificial overlapping slits."""
    points = list(outer)
    hole_indices = []
    for hole in holes:
        hole_indices.append(len(points))
        points.extend(hole['points'])
    outer_node = linked_ring(points, 0, len(outer))
    if outer_node is None:
        raise ValueError('outer plate loop cannot be linked for triangulation')
    if hole_indices:
        outer_node = eliminate_holes(points, hole_indices, outer_node)
    raw = []
    earcut_linked(outer_node, raw)
    if len(raw) != len(points) + 2 * len(hole_indices) - 2:
        raise ValueError('unexpected planar triangle count %d' % len(raw))

    expected_area = signed_area(outer) + sum(signed_area(hole['points']) for hole in holes)
    checked = []
    triangle_area = 0.0
    for a_index, b_index, c_index in raw:
        triangle_points = [points[a_index], points[b_index], points[c_index]]
        area = signed_area(triangle_points)
        if area < 0.0:
            b_index, c_index = c_index, b_index
            area = -area
        if area <= 1.0e-12:
            raise ValueError('ear triangulation emitted a degenerate planar triangle')
        triangle_area += area
        checked.append((a_index, b_index, c_index))
    if abs(triangle_area - expected_area) > max(1.0e-7, abs(expected_area) * 1.0e-9):
        raise ValueError('planar triangulation area mismatch: expected %.12f got %.12f' % (expected_area, triangle_area))
    return points, checked, expected_area

def add_triangle(triangles, a, b, c):
    normal = normal_for(a, b, c)
    if sum(component * component for component in normal) <= 0.0:
        raise ValueError('degenerate triangle')
    triangles.append((a, b, c))


def extrude_triangulated_face(planar_points, surface_triangles, outer, holes, thickness):
    triangles = []
    half = thickness / 2.0

    def point3(point, z):
        return (point[0], point[1], z)

    for a_index, b_index, c_index in surface_triangles:
        a2 = planar_points[a_index]
        b2 = planar_points[b_index]
        c2 = planar_points[c_index]
        add_triangle(triangles, point3(a2, half), point3(b2, half), point3(c2, half))
        add_triangle(triangles, point3(a2, -half), point3(c2, -half), point3(b2, -half))

    def add_side_wall(loop):
        count = len(loop)
        for index in range(count):
            following = (index + 1) % count
            b0 = point3(loop[index], -half)
            b1 = point3(loop[following], -half)
            t0 = point3(loop[index], half)
            t1 = point3(loop[following], half)
            add_triangle(triangles, b0, b1, t1)
            add_triangle(triangles, b0, t1, t0)

    # The outer loop is CCW.  Hole loops are already clockwise, so the same
    # local ordering correctly points their normals into the empty bore.
    add_side_wall(outer)
    for hole in holes:
        add_side_wall(hole['points'])
    return triangles



def write_binary_stl(path, triangles, header_text):
    count = len(triangles)
    header = header_text.encode('ascii')[:80].ljust(80, b' ')
    with path.open('wb') as output:
        output.write(header)
        output.write(struct.pack('<I', count))
        for a, b, c in triangles:
            normal = normal_for(a, b, c)
            output.write(struct.pack('<3f', *normal))
            output.write(struct.pack('<3f', *a))
            output.write(struct.pack('<3f', *b))
            output.write(struct.pack('<3f', *c))
            output.write(struct.pack('<H', 0))
    expected_bytes = 84 + count * 50
    if path.stat().st_size != expected_bytes:
        raise AssertionError('binary STL byte length mismatch for ' + path.name)
    return count


def mesh_volume(triangles):
    volume = 0.0
    for a, b, c in triangles:
        volume += (a[0] * (b[1] * c[2] - b[2] * c[1])
                   - a[1] * (b[0] * c[2] - b[2] * c[0])
                   + a[2] * (b[0] * c[1] - b[1] * c[0])) / 6.0
    return volume


def regular_polygon_loop(center, radius, segments, clockwise=True, start_angle=0.0):
    """Return a regular XY polygon loop with exact shared vertex coordinates."""
    if radius <= 0.0 or segments < 3:
        raise ValueError('invalid regular polygon loop')
    direction = -1.0 if clockwise else 1.0
    points = []
    for index in range(segments):
        angle = start_angle + direction * TAU * index / segments
        points.append((
            center[0] + radius * math.cos(angle),
            center[1] + radius * math.sin(angle),
        ))
    if clockwise and signed_area(points) >= 0.0:
        raise ValueError('clockwise polygon loop has the wrong orientation')
    if not clockwise and signed_area(points) <= 0.0:
        raise ValueError('counter-clockwise polygon loop has the wrong orientation')
    return points


def revolution_ring(center, radius, z, segments):
    """CCW ring in the XY plane, using the plate hole loop's exact vertices."""
    loop = list(reversed(regular_polygon_loop((0.0, 0.0), radius, segments, clockwise=True)))
    return [(center[0] + x, center[1] + y, z) for x, y in loop]


def add_revolution_profile(triangles, center, profile, segments):
    """Add outward-oriented surface bands for a z/radius surface of revolution.

    ``profile`` is an ordered sequence of ``(z, radius)`` rings from the base
    of the exposed post upward.  Adjacent rings may share z (an annular horizontal
    shoulder) or radius (a cylindrical wall).  Every ring uses one aligned CCW
    angular grid, so adjacent bands share exact directed boundary edges.
    """
    if len(profile) < 2:
        raise ValueError('a revolution profile needs at least two rings')
    rings = [revolution_ring(center, radius, z, segments) for z, radius in profile]
    for ring_index in range(len(rings) - 1):
        lower = rings[ring_index]
        upper = rings[ring_index + 1]
        z0 = profile[ring_index][0]
        z1 = profile[ring_index + 1][0]
        r0 = profile[ring_index][1]
        r1 = profile[ring_index + 1][1]
        if abs(z0 - z1) <= 1.0e-12 and abs(r0 - r1) <= 1.0e-12:
            raise ValueError('revolution profile contains a duplicate ring')
        for index in range(segments):
            following = (index + 1) % segments
            p00 = lower[index]
            p01 = lower[following]
            p10 = upper[index]
            p11 = upper[following]
            add_triangle(triangles, p00, p01, p11)
            add_triangle(triangles, p00, p11, p10)


def add_revolution_cap(triangles, center, radius, z, segments, upward=True):
    """Add a triangular disk cap sharing a revolution ring's exact boundary."""
    ring = revolution_ring(center, radius, z, segments)
    center_point = (center[0], center[1], z)
    for index in range(segments):
        following = (index + 1) % segments
        if upward:
            add_triangle(triangles, center_point, ring[index], ring[following])
        else:
            add_triangle(triangles, center_point, ring[following], ring[index])


def solid_revolution_mesh(profile, segments=BORE_SEGMENTS):
    """Build a closed solid of revolution about the Z axis as one shell."""
    triangles = []
    bottom_z, bottom_radius = profile[0]
    top_z, top_radius = profile[-1]
    add_revolution_cap(triangles, (0.0, 0.0), bottom_radius, bottom_z, segments, upward=False)
    add_revolution_profile(triangles, (0.0, 0.0), profile, segments)
    add_revolution_cap(triangles, (0.0, 0.0), top_radius, top_z, segments, upward=True)
    return triangles



# ---------------------------------------------------------------------------
# Kit-specific planar profiles and solids
# ---------------------------------------------------------------------------


def distance_2d(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def compensated_hole(center, segments=BORE_SEGMENTS, start_angle=0.0):
    """Clockwise regular-polygon bore whose flats are tangent to the ideal circle."""
    points = []
    for index in range(segments):
        angle = start_angle - TAU * index / segments
        points.append((
            center[0] + BORE_POLYGON_RADIUS_MM * math.cos(angle),
            center[1] + BORE_POLYGON_RADIUS_MM * math.sin(angle),
        ))
    if signed_area(points) >= 0.0:
        raise ValueError('bore loop is not clockwise')
    return {
        'points': points,
        'center': center,
        'ideal_diameter_mm': IDEAL_BORE_DIAMETER_MM,
        'polygon_radius_mm': BORE_POLYGON_RADIUS_MM,
        'segments': segments,
    }


def capsule_outline(length, radius, cap_segments=LINK_CAP_SEGMENTS):
    """CCW stadium boundary for a two-hole link, centers at (0,0) and (L,0)."""
    if length <= radius * 1.5:
        raise ValueError('link is too short for its end bosses')
    points = []
    # Left semicircle: top-left around the left side to bottom-left.
    for step in range(cap_segments + 1):
        angle = math.pi / 2.0 + math.pi * step / cap_segments
        points.append((radius * math.cos(angle), radius * math.sin(angle)))
    # Right semicircle: bottom-right around the right side to top-right.
    for step in range(cap_segments + 1):
        angle = 3.0 * math.pi / 2.0 + math.pi * step / cap_segments
        points.append((length + radius * math.cos(angle), radius * math.sin(angle)))
    if signed_area(points) <= 0.0:
        raise ValueError('capsule outline is not counter-clockwise')
    return points


def rounded_rectangle(width, height, radius, corner_segments=8):
    """CCW rounded rectangle in the positive XY quadrant with lower-left at (0,0)."""
    if radius <= 0.0 or radius * 2.0 >= min(width, height):
        raise ValueError('invalid rounded-rectangle corner radius')
    half_pi = math.pi / 2.0
    corners = [
        (width - radius, radius, -half_pi),
        (width - radius, height - radius, 0.0),
        (radius, height - radius, half_pi),
        (radius, radius, math.pi),
    ]
    points = []
    for center_x, center_y, start_angle in corners:
        for step in range(corner_segments + 1):
            angle = start_angle + half_pi * step / corner_segments
            point = (center_x + radius * math.cos(angle), center_y + radius * math.sin(angle))
            if points and distance_2d(point, points[-1]) < 1.0e-12:
                continue
            points.append(point)
    if signed_area(points) <= 0.0:
        raise ValueError('rounded rectangle is not counter-clockwise')
    return points


def translate_triangles(triangles, offset):
    ox, oy, oz = offset
    return [
        (
            (a[0] + ox, a[1] + oy, a[2] + oz),
            (b[0] + ox, b[1] + oy, b[2] + oz),
            (c[0] + ox, c[1] + oy, c[2] + oz),
        )
        for a, b, c in triangles
    ]


def rotate_translate_triangles(triangles, angle_deg, offset):
    angle = math.radians(angle_deg)
    ca = math.cos(angle)
    sa = math.sin(angle)
    ox, oy, oz = offset
    result = []
    for a, b, c in triangles:
        transformed = []
        for point in (a, b, c):
            x = point[0] * ca - point[1] * sa + ox
            y = point[0] * sa + point[1] * ca + oy
            transformed.append((x, y, point[2] + oz))
        result.append(tuple(transformed))
    return result


def extrude_face_at_zero(outer, holes, thickness):
    planar_points, surface_triangles, planar_area = triangulate_face_with_holes(outer, holes)
    triangles = extrude_triangulated_face(planar_points, surface_triangles, outer, holes, thickness)
    # The kernel extrudes about z=0; shift the solid so its print face is z=0.
    triangles = translate_triangles(triangles, (0.0, 0.0, thickness / 2.0))
    return triangles, planar_area, len(surface_triangles), len(planar_points)


def add_planar_face(triangles, planar_points, surface_triangles, z, upward):
    for a_index, b_index, c_index in surface_triangles:
        a2 = planar_points[a_index]
        b2 = planar_points[b_index]
        c2 = planar_points[c_index]
        a = (a2[0], a2[1], z)
        b = (b2[0], b2[1], z)
        c = (c2[0], c2[1], z)
        if upward:
            add_triangle(triangles, a, b, c)
        else:
            add_triangle(triangles, a, c, b)


def add_side_wall_range(triangles, loop, z_bottom, z_top):
    count = len(loop)
    for index in range(count):
        following = (index + 1) % count
        b0 = (loop[index][0], loop[index][1], z_bottom)
        b1 = (loop[following][0], loop[following][1], z_bottom)
        t0 = (loop[index][0], loop[index][1], z_top)
        t1 = (loop[following][0], loop[following][1], z_top)
        add_triangle(triangles, b0, b1, t1)
        add_triangle(triangles, b0, t1, t0)





# ---------------------------------------------------------------------------
# Kit-specific solids, kinematics, and clearance auditing
# ---------------------------------------------------------------------------


def slotted_pin_mesh(shaft_top, segments=PIN_ANGULAR_SEGMENTS):
    """Build one truly slotted snap-fit pin as a single manifold shell.

    Four 50-degree flexure fingers are separated by four 40-degree axial
    slots.  Wider-than-nozzle slots terminate in a horizontal floor inside
    the shaft and connect to a central relief bore.  The mesh is generated on
    one aligned cylindrical grid, so slot walls, bore walls, outer walls, and
    floors share exact boundary edges instead of relying on overlapping solids.
    """
    if segments % 36 != 0:
        raise ValueError('pin angular segment count must align with the 10-degree slot grid')
    z_slot = shaft_top - 5.0
    z_relief = z_slot - 1.4
    z_top = shaft_top + 2.0
    r_inner = PIN_RELIEF_RADIUS_MM
    profile = [
        (z_slot, 2.5),
        (shaft_top - 0.35, 2.5),
        (shaft_top + 0.1, 2.36),
        (shaft_top + 0.9, SNAP_RIDGE_RADIUS_MM),
        (z_top - 0.35, 2.35),
        (z_top, 1.8),
    ]
    units = []
    for index in range(segments):
        angle = TAU * index / segments
        units.append((math.cos(angle), math.sin(angle)))

    def point(radius, z, index):
        return (radius * units[index][0], radius * units[index][1], z)

    def material_segment(index):
        # Segment index spans index -> index+1.  Each 90-degree quadrant has
        # half of one slot, a continuous finger, then half of the next slot.
        degrees = ((index + 0.5) * 360.0 / segments) % 90.0
        half_slot = PIN_SLOT_WIDTH_DEG / 2.0
        return half_slot <= degrees < 90.0 - half_slot

    def boundary_kind(index):
        degrees = (index * 360.0 / segments) % 90.0
        half_slot = PIN_SLOT_WIDTH_DEG / 2.0
        if abs(degrees - half_slot) < 1.0e-8:
            return 'start'
        if abs(degrees - (90.0 - half_slot)) < 1.0e-8:
            return 'end'
        return None

    def radius_at(z):
        for index in range(len(profile) - 1):
            z0, r0 = profile[index]
            z1, r1 = profile[index + 1]
            if abs(z - z0) < 1.0e-12:
                return r0
            if abs(z - z1) < 1.0e-12:
                return r1
            if z0 < z < z1:
                return r0 + (r1 - r0) * (z - z0) / (z1 - z0)
        raise ValueError('pin profile interpolation outside slotted region')

    triangles = []

    # Bottom flange cap, oriented downward.
    center_bottom = (0.0, 0.0, 0.0)
    for index in range(segments):
        following = (index + 1) % segments
        add_triangle(triangles, center_bottom, point(PIN_FLANGE_RADIUS_MM, 0.0, following), point(PIN_FLANGE_RADIUS_MM, 0.0, index))

    # Outer flange cylinder.
    for index in range(segments):
        following = (index + 1) % segments
        p00 = point(PIN_FLANGE_RADIUS_MM, 0.0, index)
        p01 = point(PIN_FLANGE_RADIUS_MM, 0.0, following)
        p10 = point(PIN_FLANGE_RADIUS_MM, 1.2, index)
        p11 = point(PIN_FLANGE_RADIUS_MM, 1.2, following)
        add_triangle(triangles, p00, p01, p11)
        add_triangle(triangles, p00, p11, p10)

    # Exposed upward flange shoulder from the flange radius to the 5.0 mm shank.
    for index in range(segments):
        following = (index + 1) % segments
        inner_i = point(2.5, 1.2, index)
        inner_j = point(2.5, 1.2, following)
        outer_i = point(PIN_FLANGE_RADIUS_MM, 1.2, index)
        outer_j = point(PIN_FLANGE_RADIUS_MM, 1.2, following)
        add_triangle(triangles, inner_i, outer_i, outer_j)
        add_triangle(triangles, inner_i, outer_j, inner_j)

    # Full cylindrical precision shank below the slot floor.
    for index in range(segments):
        following = (index + 1) % segments
        p00 = point(2.5, 1.2, index)
        p01 = point(2.5, 1.2, following)
        p10 = point(2.5, z_slot, index)
        p11 = point(2.5, z_slot, following)
        add_triangle(triangles, p00, p01, p11)
        add_triangle(triangles, p00, p11, p10)

    # Full circular central relief bore below the slot floor.  Its normals
    # point inward toward the empty bore.
    for index in range(segments):
        following = (index + 1) % segments
        p00 = point(r_inner, z_relief, index)
        p01 = point(r_inner, z_relief, following)
        p10 = point(r_inner, z_slot, index)
        p11 = point(r_inner, z_slot, following)
        add_triangle(triangles, p00, p11, p01)
        add_triangle(triangles, p00, p10, p11)

    # Relief bore floor disk, facing upward into the empty bore.
    center_relief = (0.0, 0.0, z_relief)
    for index in range(segments):
        following = (index + 1) % segments
        add_triangle(triangles, center_relief, point(r_inner, z_relief, index), point(r_inner, z_relief, following))

    # Outer surfaces of the four independent snap fingers.
    for level in range(len(profile) - 1):
        z0, r0 = profile[level]
        z1, r1 = profile[level + 1]
        for index in range(segments):
            if not material_segment(index):
                continue
            following = (index + 1) % segments
            p00 = point(r0, z0, index)
            p01 = point(r0, z0, following)
            p10 = point(r1, z1, index)
            p11 = point(r1, z1, following)
            add_triangle(triangles, p00, p01, p11)
            add_triangle(triangles, p00, p11, p10)

    # Inner relief-bore surfaces of the snap fingers.
    for level in range(len(profile) - 1):
        z0, _r0 = profile[level]
        z1, _r1 = profile[level + 1]
        for index in range(segments):
            if not material_segment(index):
                continue
            following = (index + 1) % segments
            p00 = point(r_inner, z0, index)
            p01 = point(r_inner, z0, following)
            p10 = point(r_inner, z1, index)
            p11 = point(r_inner, z1, following)
            add_triangle(triangles, p00, p11, p01)
            add_triangle(triangles, p00, p10, p11)

    # Flat annular top surfaces of the separated fingers.
    r_top_outer = profile[-1][1]
    for index in range(segments):
        if not material_segment(index):
            continue
        following = (index + 1) % segments
        inner_i = point(r_inner, z_top, index)
        inner_j = point(r_inner, z_top, following)
        outer_i = point(r_top_outer, z_top, index)
        outer_j = point(r_top_outer, z_top, following)
        add_triangle(triangles, inner_i, outer_i, outer_j)
        add_triangle(triangles, inner_i, outer_j, inner_j)

    # Horizontal floors at the bottom of the axial slots.
    r_slot_outer = profile[0][1]
    for index in range(segments):
        if material_segment(index):
            continue
        following = (index + 1) % segments
        inner_i = point(r_inner, z_slot, index)
        inner_j = point(r_inner, z_slot, following)
        outer_i = point(r_slot_outer, z_slot, index)
        outer_j = point(r_slot_outer, z_slot, following)
        add_triangle(triangles, inner_i, outer_i, outer_j)
        add_triangle(triangles, inner_i, outer_j, inner_j)

    # Radial vertical slot walls.  Start and end boundaries are wound in
    # opposite directions so their normals face into the empty slots.
    z_levels = [z for z, _radius in profile]
    for index in range(segments):
        kind = boundary_kind(index)
        if kind is None:
            continue
        for level in range(len(z_levels) - 1):
            z0 = z_levels[level]
            z1 = z_levels[level + 1]
            r_outer0 = radius_at(z0)
            r_outer1 = radius_at(z1)
            inner_bottom = point(r_inner, z0, index)
            inner_top = point(r_inner, z1, index)
            outer_bottom = point(r_outer0, z0, index)
            outer_top = point(r_outer1, z1, index)
            if kind == 'start':
                add_triangle(triangles, inner_bottom, outer_bottom, outer_top)
                add_triangle(triangles, inner_bottom, outer_top, inner_top)
            else:
                add_triangle(triangles, inner_bottom, outer_top, outer_bottom)
                add_triangle(triangles, inner_bottom, inner_top, outer_top)

    return {
        'triangles': triangles,
        'shaft_top_z_mm': shaft_top,
        'overall_height_mm': z_top,
        'slot_floor_z_mm': z_slot,
        'relief_floor_z_mm': z_relief,
        'central_relief_bore_diameter_mm': r_inner * 2.0,
        'snap_ridge_max_diameter_mm': SNAP_RIDGE_RADIUS_MM * 2.0,
        'snap_ridge_radial_interference_mm': SNAP_RIDGE_RADIAL_INTERFERENCE_MM,
        'slot_count': 4,
        'slot_width_deg': PIN_SLOT_WIDTH_DEG,
        'finger_width_deg': PIN_FINGER_WIDTH_DEG,
        'slot_width_at_relief_bore_mm': math.radians(PIN_SLOT_WIDTH_DEG) * r_inner,
        'flexure_radial_wall_mm': 2.5 - r_inner,
    }


def annular_spacer_mesh(outer_radius, inner_radius, height, segments=64):
    """Build a flat annular tier-spacing collar as one manifold shell."""
    if outer_radius <= inner_radius or inner_radius <= 0.0 or height <= 0.0:
        raise ValueError('invalid annular spacer dimensions')
    units = []
    for index in range(segments):
        angle = TAU * index / segments
        units.append((math.cos(angle), math.sin(angle)))

    def point(radius, z, index):
        return (radius * units[index][0], radius * units[index][1], z)

    triangles = []
    for index in range(segments):
        following = (index + 1) % segments
        # Outer cylindrical wall, normals outward.
        p00 = point(outer_radius, 0.0, index)
        p01 = point(outer_radius, 0.0, following)
        p10 = point(outer_radius, height, index)
        p11 = point(outer_radius, height, following)
        add_triangle(triangles, p00, p01, p11)
        add_triangle(triangles, p00, p11, p10)

        # Inner cylindrical wall, normals into the empty shaft bore.
        q00 = point(inner_radius, 0.0, index)
        q01 = point(inner_radius, 0.0, following)
        q10 = point(inner_radius, height, index)
        q11 = point(inner_radius, height, following)
        add_triangle(triangles, q00, q11, q01)
        add_triangle(triangles, q00, q10, q11)

        # Top annulus, normal upward.
        add_triangle(triangles, q10, p10, p11)
        add_triangle(triangles, q10, p11, q11)

        # Bottom annulus, normal downward.
        add_triangle(triangles, q00, p01, p00)
        add_triangle(triangles, q00, q01, p01)
    return triangles


def transformed_point(point, angle_deg, offset):
    angle = math.radians(angle_deg)
    ca = math.cos(angle)
    sa = math.sin(angle)
    return (
        point[0] * ca - point[1] * sa + offset[0],
        point[0] * sa + point[1] * ca + offset[1],
    )


