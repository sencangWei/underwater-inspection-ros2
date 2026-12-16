"""Local, authored geology and cold-water coral-inspired presentation geometry."""

from xml.etree import ElementTree as ET

import numpy as np


STATION_HALF_WIDTH = 9.0  # protect existing station relief and its anchors in both axes
LOOKS = {
    "peripheral_rock": "0.34 0.31 0.27",
    "coral_ivory": "0.87 0.85 0.73",
    "coral_cream": "0.74 0.63 0.46",
    "coral_amber": "0.77 0.40 0.23",
}
REFERENCE = "https://www.fisheries.noaa.gov/national/habitat-conservation/deep-sea-coral-habitat"


def smoothstep(x):
    t = np.clip(x, 0, 1)
    return t * t * (3 - 2 * t)


def sculpt_periphery(depth, spacing):
    """Return relief and exposed rock/scour masks without moving station or boundaries."""
    y, x = np.indices(depth.shape, dtype=float)
    x = (x - (depth.shape[1] - 1) / 2) * spacing
    y = (y - (depth.shape[0] - 1) / 2) * spacing
    outer = np.minimum(np.max(x) - abs(x), np.max(y) - abs(y))
    peripheral = (np.maximum(abs(x), abs(y)) - STATION_HALF_WIDTH) / 2.1
    border = smoothstep(peripheral) * smoothstep(outer / 2.4)

    def lobe(cx, cy, length, width, angle, phase):
        # A finite, gently broken ledge rather than a rectangular step.
        dx, dy = x - cx, y - cy
        u = dx * np.cos(angle) + dy * np.sin(angle)
        v = -dx * np.sin(angle) + dy * np.cos(angle)
        bend = 0.38 * np.sin(0.66 * u + phase) + 0.19 * np.sin(1.26 * u)
        return np.clip(1 - (u / length)**4 - ((v - bend) / width)**2, 0, 1)**2

    raised, rock, depressed, scour = [np.zeros_like(depth) for _ in range(4)]
    for cx, cy, length, width, angle, amplitude in (
        (5.8, 11.2, 6.5, 3.6, -0.42, 1.20),
        (13.8, 3.3, 6.3, 3.8, 1.10, 1.45),
        (-12.0, 9.4, 6.4, 3.2, 1.43, 1.11),
        (-3.3, -11.4, 9.4, 3.5, 0.40, 1.23),
        (10.7, -11.9, 6.1, 3.0, 0.69, 0.93),
        (-12.3, -3.7, 6.0, 3.2, 1.21, 1.02),
        (-7.5, 18.9, 8.8, 3.2, -0.35, 0.86),
    ):
        ledge = lobe(cx, cy, length, width, angle, cx / 3.0)
        fractures = 0.93 + 0.11 * np.sin(2.4 * x + 1.8 * y) + 0.06 * np.sin(3.6 * y - 1.2 * x)
        raised = np.maximum(raised, amplitude * ledge * fractures)
        rock = np.maximum(rock, ledge)
    for cx, cy, length, width, angle, amplitude in (
        (-1.5, 13.2, 8.2, 2.1, 0.96, 0.97),
        (13.2, -6.9, 7.2, 2.2, -0.74, 0.96),
        (-8.8, -15.9, 9.0, 2.3, 0.28, 1.08),
        (2.0, 19.6, 7.5, 1.9, 0.63, 0.82),
    ):
        gully = lobe(cx, cy, length, width, angle, cy / 5.0)
        depressed = np.maximum(depressed, amplitude * gully)
        scour = np.maximum(scour, gully)

    delta = (depressed - raised) * border
    amended = depth + delta
    if amended.min() <= 0:
        raise ValueError("peripheral demonstration relief would emerge above the vertical datum")
    metrics = {
        "max_raise_m": round(float(-delta.min()), 3),
        "max_deepen_m": round(float(delta.max()), 3),
        "modified_grid_points": int(np.count_nonzero(delta)),
        "protected_station_half_width_m": STATION_HALF_WIDTH,
    }
    return amended, rock * border, scour * border, metrics


class Mesh:
    """Write tiny, triangulated OBJ batches without external textures or MTL files."""

    def __init__(self):
        self.vertices = []
        self.faces = []

    def frustum(self, near, far):
        """Join two equal rings, CCW from near toward far, and close both caps."""
        first = len(self.vertices) + 1
        n = len(near)
        self.vertices.extend(near)
        self.vertices.extend(far)
        for i in range(n):
            a, b = first + i, first + (i + 1) % n
            self.faces.extend(((a, b, b + n), (a, b + n, a + n)))
        for i in range(1, n - 1):
            self.faces.extend(((first, first + 1 + i, first + i),
                               (first + n, first + n + i, first + n + i + 1)))

    def tube(self, start, end, start_radius, end_radius):
        axis = end - start
        axis /= np.linalg.norm(axis)
        reference = np.array([1., 0., 0.] if abs(axis[0]) < .85 else [0., 1., 0.])
        u = np.cross(axis, reference)
        u /= np.linalg.norm(u)
        v = np.cross(axis, u)
        theta = np.arange(5) * 2 * np.pi / 5
        r = np.cos(theta)[:, None] * u + np.sin(theta)[:, None] * v
        self.frustum(start + start_radius * r, end + end_radius * r)

    def write(self, path):
        vertices = np.asarray(self.vertices)
        a, b, c = vertices[np.asarray(self.faces) - 1].transpose(1, 0, 2)
        normals = np.cross(b - a, c - a)
        normals /= np.linalg.norm(normals, axis=1)[:, None]
        with path.open("w", encoding="ascii") as f:
            f.write("# Synthetic Stonefish presentation scenery, in local metres\n")
            for p in vertices:
                f.write("v {:.6f} {:.6f} {:.6f}\n".format(*p))
            # The pinned static-mesh loader does not compute missing normals.
            for normal in normals:
                f.write("vn {:.6f} {:.6f} {:.6f}\n".format(*normal))
            for i, (a, b, c) in enumerate(self.faces, 1):
                f.write(f"f {a}//{i} {b}//{i} {c}//{i}\n")


def boulder(mesh, center, radius, height, rng):
    angle = rng.uniform(0, 2 * np.pi) - np.arange(7) * 2 * np.pi / 7
    outline = rng.uniform(0.72, 1.15, angle.shape)
    xy = np.column_stack((np.cos(angle), np.sin(angle))) * outline[:, None]
    base = np.column_stack((0.8 * radius * xy, np.zeros(len(angle))))
    shoulder = np.column_stack((radius * xy, -height * rng.uniform(0.37, 0.56, len(angle))))
    crown = np.column_stack((radius * xy * rng.uniform(0.38, 0.72, len(angle))[:, None],
                             -height * rng.uniform(0.79, 1.10, len(angle))))
    mesh.frustum(center + base, center + shoulder)
    mesh.frustum(center + shoulder, center + crown)


def colony(mesh, base, height, yaw, fan, rng):
    """Tapered planar fan or more upright, radial branching form."""
    c, s = np.cos(yaw), np.sin(yaw)
    transform = np.array([[c, -s, 0], [s, c, 0], [0, 0, -1]]) * height

    def segment(a, b, r1, r2):
        mesh.tube(base + transform @ a, base + transform @ b, height * r1, height * r2)

    foot, fork, tip = np.array([[0, 0, 0], [.05, .02, .37], [.10, .04, .94]])
    segment(foot, fork, .044, .028)
    segment(fork, tip, .029, .010)
    span = 6 if fan else 4
    for j in range(span):
        level = .12 + .13 * (j // 2)
        start = fork * (level / fork[2])
        if fan:
            sign = 1 if j % 2 == 0 else -1
            reach = sign * (.45 - .069 * (j // 2))
            crown = np.array([reach, rng.uniform(-.065, .065), .78 + .067 * (j // 2)])
        else:
            azimuth = j * np.pi / 2 + rng.uniform(-.27, .27)
            reach = rng.uniform(.22, .39)
            crown = np.array([reach * np.cos(azimuth), reach * np.sin(azimuth), rng.uniform(.69, .98)])
        elbow = (start + crown) / 2 + np.array([0, 0, -.07])
        segment(start, elbow, .028, .019)
        segment(elbow, crown, .020, .007)
        twig = elbow + (crown - elbow) * .57
        for origin, length, rise in ((elbow, .22, .20), (twig, .15, .14)):
            direction = crown[:2] - origin[:2]
            direction /= np.linalg.norm(direction)
            if fan:
                direction *= .24
            branch_tip = origin + [direction[0] * length, direction[1] * length, rise]
            segment(origin, branch_tip, .014, .006)


def add_habitat(root, output, depth, spacing, sample_floor):
    """Register authored meshes as a handful of Stonefish static model bodies."""
    rng = np.random.default_rng(260718)
    batches = {look: Mesh() for look in LOOKS}
    placements = []
    north_limit = (depth.shape[1] - 1) * spacing / 2 - 1.4
    east_limit = (depth.shape[0] - 1) * spacing / 2 - 1.4

    def point(x, y):
        return (abs(x) < north_limit and abs(y) < east_limit
                and max(abs(x), abs(y)) > STATION_HALF_WIDTH + 0.9)

    # Face the near bank roughly across the default presentation view. Other
    # clusters are intentionally spread across the flanks for interactive orbit.
    centers = ((5.6, 10.8), (10.3, 9.0), (13.6, 2.9), (-11.9, 9.8), (-4.4, 12.3),
               (-3.1, -11.1), (10.3, -11.9), (-12.5, -3.3), (-7.6, 18.2),
               (0.9, -15.7), (4.6, 17.9))
    for ci, (cx, cy) in enumerate(centers):
        if not point(cx, cy):
            continue
        for j in range(3):
            azimuth = (j + rng.uniform(.1, .8)) * 2 * np.pi / 3
            distance = rng.uniform(.45, 1.85)
            x, y = cx + distance * np.cos(azimuth), cy + distance * np.sin(azimuth)
            if not point(x, y):
                continue
            radius, height = rng.uniform(.26, .70), rng.uniform(.30, .69)
            samples = sample_floor(depth, spacing, x, y, 1.7 * radius, 1.7 * radius)
            ground = float(np.max(samples))
            # Restrain debris to shelf surfaces where a convincing fraction stays visible.
            height = max(height, float(np.ptp(samples)) + .22)
            base = np.array([x, y, ground + .072])
            boulder(batches["peripheral_rock"], base, radius, height, rng)
            placements.append(["rock", *base, ground])

        count = 5 if ci < 3 else 3
        for j in range(count):
            dx, dy = (0, 0) if j == 0 else rng.uniform(-1.45, 1.45, 2)
            x, y = cx + dx, cy + dy
            if not point(x, y):
                continue
            fan = (ci + j) % 3 != 1
            look = ("coral_amber", "coral_ivory", "coral_cream")[(ci + j) % 3]
            base_samples = sample_floor(depth, spacing, x, y, .11, .11)
            ground = float(np.max(base_samples))
            base = np.array([x, y, ground + .085])
            height = rng.uniform(.40, .91) if j else rng.uniform(.85, 1.19)
            yaw = (np.arctan2(cy, cx) + np.pi / 2 + rng.uniform(-.44, .44)
                   if j == 0 else rng.uniform(0, np.pi * 2))
            colony(batches[look], base, height, yaw, fan, rng)
            placements.append(["fan" if fan else "branching", *base, ground])

    index = list(root).index(root.find("contact"))
    triangles = {}
    for look, mesh in batches.items():
        if not mesh.faces:
            continue
        path = output / f"{look}.obj"
        mesh.write(path)
        ET.SubElement(root.find("looks"), "look", name=look, rgb=LOOKS[look], roughness="0.90")
        obj = ET.Element("static", name=look, type="model")
        physical = ET.SubElement(obj, "physical")
        ET.SubElement(physical, "mesh", filename=str(path), convex="false")
        ET.SubElement(physical, "origin", xyz="0 0 0", rpy="0 0 0")
        ET.SubElement(obj, "material", name="Rock")
        ET.SubElement(obj, "look", name=look)
        ET.SubElement(obj, "world_transform", xyz="0 0 0", rpy="0 0 0")
        root.insert(index, obj)
        index += 1
        triangles[look] = len(mesh.faces)

    return {
        "scope": "authored scenery inspired by deep cold-water corals, not observed habitat or fauna at the surveyed site",
        "design_reference": REFERENCE,
        "coordinates": "kind, north_m, east_m, base_depth_m, deepest_covered_grid_vertex_m",
        "placements": [[kind, *[round(float(a), 4) for a in xyz]] for kind, *xyz in placements],
        "mesh_triangles": triangles,
    }
