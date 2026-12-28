import math
import pygame

INK = (20, 20, 20)


class RigidBody:
    """Base class for movable bodies with local/world coordinate transforms."""
    def __init__(self, mass=5.0, friction=0.2):
        self.angle = 0.0
        self.mass = float(mass)
        self.friction = float(friction)
        self.velocity = pygame.Vector2()
        self.acceleration = pygame.Vector2()
        self.angular_velocity = 0.0  # radians/second

    def local_to_world(self, point):
        return self.position + pygame.Vector2(point).rotate(self.angle)

    def world_to_local(self, point):
        return (pygame.Vector2(point) - self.position).rotate(-self.angle)

    def rotate(self, degrees):
        self.angle = (self.angle + degrees) % 360

    def move(self, delta):
        self.position += pygame.Vector2(delta)

    def attach_point(self, world_point):
        """Store a world point in this body's local coordinates."""
        return self.world_to_local(world_point)

    def resolve_point(self, local_point):
        return self.local_to_world(local_point)


class Block(RigidBody):
    def __init__(self, x, y, width=60, height=40, mass=5.0, friction=0.2):
        super().__init__(mass, friction)
        self.x, self.y = float(x), float(y)
        self.width, self.height = float(width), float(height)

    @property
    def position(self):
        return pygame.Vector2(self.x + self.width / 2, self.y + self.height / 2)

    @position.setter
    def position(self, value):
        value = pygame.Vector2(value)
        self.x = value.x - self.width / 2
        self.y = value.y - self.height / 2

    def vertices(self):
        w, h = self.width / 2, self.height / 2
        return [self.local_to_world(p) for p in
                [(-w, -h), (w, -h), (w, h), (-w, h)]]

    def contains(self, point):
        local = self.world_to_local(point)
        return abs(local.x) <= self.width / 2 and abs(local.y) <= self.height / 2

    def draw(self, surface, selected=False):
        pts = [(round(p.x), round(p.y)) for p in self.vertices()]
        pygame.draw.polygon(surface, INK, pts, 2)
        if selected:
            pygame.draw.polygon(surface, (100, 100, 100), pts, 1)


class Wedge(RigidBody):
    def __init__(self, x, y, width, height, mass=5.0, friction=0.2):
        super().__init__(mass, friction)
        self.vertices_local = [
            pygame.Vector2(-width / 3, height / 3),
            pygame.Vector2(2 * width / 3, height / 3),
            pygame.Vector2(-width / 3, -2 * height / 3),
        ]
        self.position = pygame.Vector2(x + width / 3, y + 2 * height / 3)

    @property
    def vertices(self):
        return [self.local_to_world(p) for p in self.vertices_local]

    def points(self):
        return [(round(p.x), round(p.y)) for p in self.vertices]

    def contains(self, point):
        x, y = point
        pts = self.points()
        inside = False
        j = len(pts) - 1
        for i in range(len(pts)):
            xi, yi = pts[i]
            xj, yj = pts[j]
            if ((yi > y) != (yj > y)) and (
                x < (xj - xi) * (y - yi) / ((yj - yi) or 1e-9) + xi
            ):
                inside = not inside
            j = i
        return inside

    def vertex_at(self, point, radius=11):
        mouse = pygame.Vector2(point)
        for index, vertex in enumerate(self.vertices):
            if vertex.distance_to(mouse) <= radius:
                return index
        return None

    def set_vertex_world(self, index, point):
        self.vertices_local[index] = self.world_to_local(point)

    def angle_degrees(self):
        # Inclination of the sloping face relative to the horizontal base.
        # Use absolute components so screen coordinates (y downward) do not
        # flip the reported angle into an obtuse/negative value.
        base_right = self.vertices[1]
        apex = self.vertices[2]
        slope = apex - base_right
        return math.degrees(math.atan2(abs(slope.y), abs(slope.x)))

    def draw(self, surface, selected=False):
        pygame.draw.polygon(surface, INK, self.points(), 2)
        if selected:
            for p in self.vertices:
                pygame.draw.circle(surface, INK, (round(p.x), round(p.y)), 5, 1)


class Disk(RigidBody):
    def __init__(self, center, radius=30, mass=5.0, friction=0.2):
        super().__init__(mass, friction)
        self.position = pygame.Vector2(center)
        self.radius = float(radius)

    def contains(self, point):
        return self.position.distance_to(point) <= self.radius

    def draw(self, surface, selected=False):
        c = (round(self.position.x), round(self.position.y))
        pygame.draw.circle(surface, INK, c, max(2, round(self.radius)), 2)
        tip = self.local_to_world((self.radius, 0))
        pygame.draw.line(surface, INK, c, (round(tip.x), round(tip.y)), 1)
        if selected:
            pygame.draw.circle(surface, (100, 100, 100), c, round(self.radius + 5), 1)


class Pulley(RigidBody):
    """Dynamic circular pulley; a mounted hinge constrains its centre."""
    def __init__(self, center, radius=28, mass=2.0):
        super().__init__(mass=mass, friction=0.25)
        self._center = pygame.Vector2(center)
        self.radius = float(radius)
        self.hinge_body = None
        self.hinge_local = None

    @property
    def center(self):
        if self.hinge_body is not None:
            return self.hinge_body.resolve_point(self.hinge_local)
        return self._center

    @center.setter
    def center(self, point):
        point = pygame.Vector2(point)
        if self.hinge_body is not None:
            self.hinge_local = self.hinge_body.attach_point(point)
        else:
            self._center = point

    @property
    def position(self):
        return self.center

    @position.setter
    def position(self, point):
        self.center = point

    @property
    def hinge_point(self):
        return self.center

    def attach_to(self, body, world_point):
        self.hinge_body = body
        self.hinge_local = body.attach_point(world_point)
        self._center = pygame.Vector2(world_point)

    def detach(self):
        self._center = self.center.copy()
        self.hinge_body = None
        self.hinge_local = None

    def move(self, delta):
        self.center = self.center + pygame.Vector2(delta)

    def rotate(self, degrees):
        self.angle = (self.angle + degrees) % 360

    def contains(self, point):
        return self.center.distance_to(point) <= self.radius + 5

    def hinge_hit(self, point, radius=12):
        return self.center.distance_to(point) <= radius

    def draw(self, surface, selected=False):
        c = (round(self.center.x), round(self.center.y))
        pygame.draw.circle(surface, INK, c, max(3, round(self.radius)), 2)
        spoke = self.center + pygame.Vector2(self.radius * 0.72, 0).rotate(self.angle)
        pygame.draw.line(surface, INK, c, (round(spoke.x), round(spoke.y)), 1)
        # The central double-ring is the draggable hinge/attachment handle.
        pygame.draw.circle(surface, INK, c, 7, 2)
        pygame.draw.circle(surface, INK, c, 2)
        if selected:
            pygame.draw.circle(surface, (100, 100, 100), c, round(self.radius + 5), 1)


class Rope:
    """A visual rope with independently draggable, body-anchored endpoints."""
    def __init__(self, start, end):
        self._start = pygame.Vector2(start)
        self._end = pygame.Vector2(end)
        self.start_anchor = None  # (RigidBody, local_point)
        self.end_anchor = None
        self.massless = True
        self.route = None
        self.rest_length = self._start.distance_to(self._end)
        self._just_created = True

    @property
    def start(self):
        if self.start_anchor is not None:
            body, local = self.start_anchor
            return body.resolve_point(local)
        return self._start

    @start.setter
    def start(self, point):
        self._start = pygame.Vector2(point)
        self.start_anchor = None

    @property
    def end(self):
        if self.end_anchor is not None:
            body, local = self.end_anchor
            return body.resolve_point(local)
        return self._end

    @end.setter
    def end(self, point):
        self._end = pygame.Vector2(point)
        self.end_anchor = None

    def attach_endpoint(self, index, body, world_point):
        anchor = (body, body.attach_point(world_point))
        if index == 0:
            self.start_anchor = anchor
            self._start = pygame.Vector2(world_point)
        else:
            self.end_anchor = anchor
            self._end = pygame.Vector2(world_point)

    def detach_endpoint(self, index):
        if index == 0:
            self._start = self.start.copy()
            self.start_anchor = None
        else:
            self._end = self.end.copy()
            self.end_anchor = None

    def endpoint_at(self, point, radius=12):
        p = pygame.Vector2(point)
        if self.start.distance_to(p) <= radius:
            return 0
        if self.end.distance_to(p) <= radius:
            return 1
        return None

    def draw(self, surface, selected=False):
        points = self.route if self.route else [self.start, self.end]
        if len(points) >= 2:
            pygame.draw.lines(
                surface, INK, False,
                [(round(p.x), round(p.y)) for p in points], 2
            )
        if selected:
            for p in (self.start, self.end):
                pygame.draw.circle(surface, INK, (round(p.x), round(p.y)), 6, 1)


class Spring:
    """Visual spring with optional body-mounted endpoints and a rest length."""
    def __init__(self, start, end, coils=9, amplitude=8, spring_constant=100.0):
        self._start, self._end = pygame.Vector2(start), pygame.Vector2(end)
        self.start_anchor = self.end_anchor = None
        self.coils, self.amplitude = coils, amplitude
        self.spring_constant = float(spring_constant)  # N/m
        self.damping = 1.5  # N s/m
        self.rest_length = self._start.distance_to(self._end)

    @property
    def start(self):
        if self.start_anchor:
            body, local = self.start_anchor
            return body.resolve_point(local)
        return self._start

    @start.setter
    def start(self, value):
        self._start = pygame.Vector2(value)
        self.start_anchor = None

    @property
    def end(self):
        if self.end_anchor:
            body, local = self.end_anchor
            return body.resolve_point(local)
        return self._end

    @end.setter
    def end(self, value):
        self._end = pygame.Vector2(value)
        self.end_anchor = None

    def attach_endpoint(self, index, body, point):
        anchor = (body, body.attach_point(point))
        if index == 0:
            self.start_anchor, self._start = anchor, pygame.Vector2(point)
        else:
            self.end_anchor, self._end = anchor, pygame.Vector2(point)

    def draw(self, surface, selected=False):
        axis = self.end - self.start
        length = axis.length()
        if length < 2:
            return
        direction = axis.normalize()
        normal = pygame.Vector2(-direction.y, direction.x)
        lead = min(12, length * 0.18)
        points = [self.start, self.start + direction * lead]
        usable = max(0, length - 2 * lead)
        for i in range(1, self.coils * 2):
            along = lead + usable * i / (self.coils * 2)
            side = self.amplitude if i % 2 else -self.amplitude
            points.append(self.start + direction * along + normal * side)
        points.extend([self.end - direction * lead, self.end])
        pygame.draw.lines(surface, INK, False, points, 2)
        if selected:
            for p in (self.start, self.end):
                pygame.draw.circle(surface, INK, (round(p.x), round(p.y)), 4, 1)


class Floor:
    """Customisable static horizontal surface; y is its top contact line."""
    def __init__(self, y, start_x, end_x, friction=0.65, restitution=0.05):
        self.y = float(y)
        self.start_x, self.end_x = int(start_x), int(end_x)
        self.friction = float(friction)
        self.restitution = float(restitution)
        self.visible = True

    def draw(self, surface):
        if not self.visible:
            return
        pygame.draw.line(surface, INK, (int(self.start_x), round(self.y)),
                         (int(self.end_x), round(self.y)), 3)
        for x in range(int(self.start_x) + 5, int(self.end_x), 18):
            pygame.draw.line(surface, INK, (x, round(self.y)),
                             (x - 8, round(self.y) + 8), 1)


def point_segment_distance(point, a, b):
    ab = b - a
    if ab.length_squared() == 0:
        return pygame.Vector2(point).distance_to(a)
    t = max(0.0, min(1.0, (pygame.Vector2(point) - a).dot(ab) / ab.length_squared()))
    return pygame.Vector2(point).distance_to(a + t * ab)


def route_rope_over_pulley(rope, pulley):
    """Return a sampled tangent/arc path if the straight rope crosses a pulley."""
    c = pulley.center
    p1, p2 = rope.start, rope.end
    r = pulley.radius + 1.5
    if point_segment_distance(c, p1, p2) > r + 5:
        return None
    d1, d2 = p1.distance_to(c), p2.distance_to(c)
    if d1 <= r or d2 <= r:
        return None

    a1 = math.atan2(p1.y - c.y, p1.x - c.x)
    a2 = math.atan2(p2.y - c.y, p2.x - c.x)
    alpha1, alpha2 = math.acos(min(1, r / d1)), math.acos(min(1, r / d2))
    candidates = []
    for s1 in (-1, 1):
        for s2 in (-1, 1):
            t1, t2 = a1 + s1 * alpha1, a2 + s2 * alpha2
            q1 = c + pygame.Vector2(math.cos(t1), math.sin(t1)) * r
            q2 = c + pygame.Vector2(math.cos(t2), math.sin(t2)) * r
            delta = (t2 - t1 + math.pi) % (2 * math.pi) - math.pi
            score = p1.distance_to(q1) + abs(delta) * r + q2.distance_to(p2)
            candidates.append((score, t1, delta, q1, q2))

    _, t1, delta, q1, q2 = min(candidates, key=lambda item: item[0])
    steps = max(8, int(abs(delta) * r / 5))
    arc = [
        c + pygame.Vector2(math.cos(t1 + delta * i / steps),
                           math.sin(t1 + delta * i / steps)) * r
        for i in range(steps + 1)
    ]
    return [p1, q1] + arc[1:-1] + [q2, p2]


def draw_gravity_indicator(surface, font, enabled=True):
    x, top, bottom = 1050, 78, 125
    color = INK if enabled else (150, 150, 150)
    pygame.draw.line(surface, color, (x, top), (x, bottom), 2)
    pygame.draw.line(surface, color, (x, bottom), (x - 6, bottom - 9), 2)
    pygame.draw.line(surface, color, (x, bottom), (x + 6, bottom - 9), 2)
    surface.blit(font.render("g", True, color), (x - 17, top + 12))
