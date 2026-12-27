import math
import pygame

INK = (20, 20, 20)


class Block:
    def __init__(self, x, y, width=60, height=40, mass=5.0, friction=0.2):
        self.x, self.y = float(x), float(y)
        self.width, self.height = float(width), float(height)
        self.mass, self.friction = float(mass), float(friction)
        self.velocity = pygame.Vector2()
        self.acceleration = pygame.Vector2()

    @property
    def rect(self):
        return pygame.Rect(round(self.x), round(self.y),
                           max(1, round(self.width)), max(1, round(self.height)))

    def contains(self, pos):
        return self.rect.collidepoint(pos)

    def draw(self, surface, selected=False):
        pygame.draw.rect(surface, INK, self.rect, 2)
        if selected:
            pygame.draw.rect(surface, (90, 90, 90), self.rect.inflate(8, 8), 1)


class Wedge:
    """A triangle whose three vertices can be dragged in Select mode."""
    def __init__(self, x, y, width, height, mass=5.0, friction=0.2):
        self.vertices = [
            pygame.Vector2(x, y + height),
            pygame.Vector2(x + width, y + height),
            pygame.Vector2(x, y),
        ]
        self.mass, self.friction = float(mass), float(friction)

    @property
    def x(self):
        return min(p.x for p in self.vertices)

    @property
    def y(self):
        return min(p.y for p in self.vertices)

    @property
    def width(self):
        return max(p.x for p in self.vertices) - self.x

    @property
    def height(self):
        return max(p.y for p in self.vertices) - self.y

    def points(self):
        return [(round(p.x), round(p.y)) for p in self.vertices]

    def angle_degrees(self):
        # Inclination of the bottom edge-to-apex slope.
        p0, p1, p2 = self.vertices
        dx, dy = p1.x - p0.x, p0.y - p2.y
        return math.degrees(math.atan2(abs(dy), abs(dx))) if dx or dy else 0.0

    def vertex_at(self, pos, radius=11):
        mouse = pygame.Vector2(pos)
        for i, point in enumerate(self.vertices):
            if point.distance_to(mouse) <= radius:
                return i
        return None

    def contains(self, pos):
        return pygame.draw.polygon  # handled by point-in-polygon below

    def draw(self, surface, selected=False, dragging_vertex=None):
        pygame.draw.polygon(surface, INK, self.points(), 2)
        if selected:
            for i, p in enumerate(self.vertices):
                pygame.draw.circle(surface, INK, (round(p.x), round(p.y)), 5, 1)
        if dragging_vertex is not None:
            label_font = pygame.font.SysFont("Arial", 17)
            label = label_font.render(f"{self.angle_degrees():.1f}°", True, INK)
            p0, p1, p2 = self.vertices
            mid = (p0 + p1 + p2) / 3
            surface.blit(label, (round(mid.x + 10), round(mid.y - 24)))


class Disk:
    def __init__(self, center, radius=30, mass=5.0, friction=0.2):
        self.center = pygame.Vector2(center)
        self.radius = float(radius)
        self.mass, self.friction = float(mass), float(friction)

    def contains(self, pos):
        return self.center.distance_to(pos) <= self.radius

    def draw(self, surface, selected=False):
        c = (round(self.center.x), round(self.center.y))
        pygame.draw.circle(surface, INK, c, max(2, round(self.radius)), 2)
        # Small centre mark distinguishes a disk from a pulley.
        pygame.draw.line(surface, INK, (c[0]-4, c[1]), (c[0]+4, c[1]), 1)
        pygame.draw.line(surface, INK, (c[0], c[1]-4), (c[0], c[1]+4), 1)
        if selected:
            pygame.draw.circle(surface, INK, c, round(self.radius + 5), 1)


class Rope:
    def __init__(self, start, end):
        self.start, self.end = pygame.Vector2(start), pygame.Vector2(end)
        self.massless = True

    def draw(self, surface, selected=False):
        pygame.draw.line(surface, INK, self.start, self.end, 2)
        if selected:
            for p in (self.start, self.end):
                pygame.draw.circle(surface, INK, (round(p.x), round(p.y)), 4, 1)


class Spring:
    def __init__(self, start, end, coils=9, amplitude=8, spring_constant=100.0):
        self.start, self.end = pygame.Vector2(start), pygame.Vector2(end)
        self.coils, self.amplitude = coils, amplitude
        self.spring_constant = float(spring_constant)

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


class Pulley:
    def __init__(self, center, radius=28, mass=2.0):
        self.center = pygame.Vector2(center)
        self.radius = float(radius)
        self.mass = float(mass)

    @property
    def rope_ends(self):
        # Idealized left/right tangent contact points.
        return (self.center + pygame.Vector2(-self.radius, 0),
                self.center + pygame.Vector2(self.radius, 0))

    def contains(self, pos):
        return self.center.distance_to(pos) <= self.radius + 5

    def draw(self, surface, selected=False):
        c = (round(self.center.x), round(self.center.y))
        pygame.draw.circle(surface, INK, c, round(self.radius), 2)
        pygame.draw.circle(surface, INK, c, 3, 2)
        if selected:
            pygame.draw.circle(surface, INK, c, round(self.radius + 5), 1)


class Floor:
    def __init__(self, y, start_x, end_x):
        self.y, self.start_x, self.end_x = y, start_x, end_x

    def draw(self, surface):
        pygame.draw.line(surface, INK, (self.start_x, self.y),
                         (self.end_x, self.y), 2)
        for x in range(self.start_x + 5, self.end_x, 18):
            pygame.draw.line(surface, INK, (x, self.y), (x - 8, self.y + 8), 1)


def point_in_polygon(point, polygon):
    x, y = point
    inside = False
    j = len(polygon) - 1
    for i in range(len(polygon)):
        xi, yi = polygon[i]
        xj, yj = polygon[j]
        if ((yi > y) != (yj > y)) and (
            x < (xj - xi) * (y - yi) / ((yj - yi) or 1e-9) + xi
        ):
            inside = not inside
        j = i
    return inside


def draw_gravity_indicator(surface, font, enabled=True):
    x, top, bottom = 1050, 78, 125
    color = INK if enabled else (150, 150, 150)
    pygame.draw.line(surface, color, (x, top), (x, bottom), 2)
    pygame.draw.line(surface, color, (x, bottom), (x - 6, bottom - 9), 2)
    pygame.draw.line(surface, color, (x, bottom), (x + 6, bottom - 9), 2)
    surface.blit(font.render("g", True, color), (x - 17, top + 12))
