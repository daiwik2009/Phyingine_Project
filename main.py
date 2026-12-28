import math
import sys
import pygame

from engine.objects import (
    Block, Wedge, Disk, Spring, Pulley, Rope, Floor,
    route_rope_over_pulley, draw_gravity_indicator,
)
from engine.physics import BODY_TYPES, step_bodies, draw_vector_arrow
from engine.equations import PIXELS_PER_METRE

pygame.init()
WIDTH, HEIGHT, FPS = 1100, 700, 60
TOOLBAR_WIDTH, FLOOR_Y = 150, 620
screen = pygame.display.set_mode((WIDTH, HEIGHT))
pygame.display.set_caption("Phyngine")
clock = pygame.time.Clock()

font = pygame.font.SysFont("Arial", 20)
small_font = pygame.font.SysFont("Arial", 14)
tiny_font = pygame.font.SysFont("Arial", 12)

BACKGROUND = (245, 245, 245)
GRID_COLOR = (225, 225, 225)
TOOLBAR_COLOR = (35, 42, 54)
BUTTON_COLOR = (52, 62, 78)
ACTIVE_COLOR = (65, 125, 190)
WHITE = (245, 245, 245)
INK = (20, 20, 20)

TOOLS = ["select", "block", "wedge", "disk", "spring", "pulley", "rope", "slingshot"]
active_tool = "select"
scene_objects = []
selected_object = None
selected_objects = []
selection_start = selection_end = None
selection_rect_active = False
dragging_vertex = None
dragging_body = False
dragging_hinge = False
dragging_rope_end = None  # (rope, endpoint index)
last_mouse = None

gravity_enabled = True
physics_running = False
launch_dragging = False
launch_start = launch_pull = None
GRAVITY = pygame.Vector2(0, 9.81)  # Scene setting only; dynamics come next.
floor = Floor(FLOOR_Y, TOOLBAR_WIDTH, WIDTH)
next_group_id = 1

buttons = {
    name: pygame.Rect(15, 72 + i * 43, 120, 36)
    for i, name in enumerate(TOOLS)
}
gravity_button = pygame.Rect(15, 40, 120, 25)
physics_button = pygame.Rect(15, 595, 120, 25)
floor_button = pygame.Rect(15, 425, 120, 30)
group_button = pygame.Rect(15, 465, 120, 30)
ungroup_button = pygame.Rect(15, 505, 120, 30)
delete_button = pygame.Rect(15, HEIGHT - 72, 120, 34)

creating_object = False
start_pos = current_pos = None

property_object = None
property_fields = []
active_property_field = None
property_text = ""


def draw_grid(surface, spacing=30):
    for x in range(TOOLBAR_WIDTH, WIDTH, spacing):
        pygame.draw.line(surface, GRID_COLOR, (x, 0), (x, HEIGHT))
    for y in range(0, HEIGHT, spacing):
        pygame.draw.line(surface, GRID_COLOR, (TOOLBAR_WIDTH, y), (WIDTH, y))


def draw_button(surface, rect, label, selected=False, danger=False):
    color = (145, 55, 55) if danger else (ACTIVE_COLOR if selected else BUTTON_COLOR)
    pygame.draw.rect(surface, color, rect, border_radius=5)
    text = small_font.render(label, True, WHITE)
    surface.blit(text, text.get_rect(center=rect.center))


def draw_toolbar(surface):
    pygame.draw.rect(surface, TOOLBAR_COLOR, (0, 0, TOOLBAR_WIDTH, HEIGHT))
    surface.blit(font.render("PHYNGINE", True, WHITE), (18, 14))
    draw_button(surface, gravity_button,
                "Gravity: ON" if gravity_enabled else "Gravity: OFF",
                gravity_enabled)
    for name, rect in buttons.items():
        draw_button(surface, rect, name.title(), active_tool == name)
    draw_button(surface, physics_button,
                "Pause physics" if physics_running else "Run physics",
                physics_running)
    draw_button(surface, floor_button, "Floor settings")
    draw_button(surface, group_button, "Group selected")
    draw_button(surface, ungroup_button, "Ungroup")
    draw_button(surface, delete_button, "Delete selected", danger=True)
    surface.blit(tiny_font.render("Shift-click / drag to select", True, WHITE),
                 (12, 548))
    surface.blit(tiny_font.render("Select + Del key also works", True, WHITE),
                 (12, HEIGHT - 31))


def make_object(tool, start, end):
    x1, y1 = start
    x2, y2 = end
    left, top = min(x1, x2), min(y1, y2)
    width, height = abs(x2 - x1), abs(y2 - y1)
    if tool == "block":
        return Block(left, top, max(width, 60), max(height, 40))
    if tool == "wedge":
        return Wedge(left, top, max(width, 70), max(height, 50))
    if tool == "disk":
        return Disk(start, max(8, int(math.dist(start, end))))
    if tool == "spring":
        return Spring(start, end)
    if tool == "pulley":
        return Pulley(start, max(8, int(math.dist(start, end))))
    if tool == "rope":
        return Rope(start, end)
    return None


def nearest_point_on_segment(point, a, b):
    ab = b - a
    if ab.length_squared() == 0:
        return a.copy()
    t = max(0.0, min(1.0, (pygame.Vector2(point) - a).dot(ab) / ab.length_squared()))
    return a + t * ab


def closest_body_point(body, point):
    """Closest valid attachment point on a block, wedge or disk."""
    point = pygame.Vector2(point)
    # If the requested hinge/rope endpoint is already inside the body,
    # preserve that exact point rather than forcing it onto the outline.
    if body.contains(point):
        return point.copy()

    if isinstance(body, Block):
        local = body.world_to_local(point)
        local.x = max(-body.width / 2, min(body.width / 2, local.x))
        local.y = max(-body.height / 2, min(body.height / 2, local.y))
        return body.local_to_world(local)

    if isinstance(body, Wedge):
        vertices = body.vertices
        candidates = [
            nearest_point_on_segment(point, vertices[i], vertices[(i + 1) % 3])
            for i in range(3)
        ]
        return min(candidates, key=lambda p: p.distance_to(point))

    if isinstance(body, Disk):
        direction = point - body.position
        if direction.length_squared() == 0:
            direction = pygame.Vector2(1, 0)
        return body.position + direction.normalize() * body.radius

    return None


def find_attachment_body(point, max_distance=24):
    """Find the closest body surface near a rope end or pulley hinge."""
    choices = []
    for body in scene_objects:
        if isinstance(body, (Block, Wedge, Disk)):
            anchor = closest_body_point(body, point)
            distance = anchor.distance_to(point)
            if body.contains(point) or distance <= max_distance:
                choices.append((distance, body, anchor))
    if not choices:
        return None
    _, body, anchor = min(choices, key=lambda item: item[0])
    return body, anchor


def attach_rope_end_if_near(rope, index):
    point = rope.start if index == 0 else rope.end
    found = find_attachment_body(point, max_distance=22)
    if found:
        body, anchor = found
        rope.attach_endpoint(index, body, anchor)


def attach_spring_end_if_near(spring, index):
    point = spring.start if index == 0 else spring.end
    found = find_attachment_body(point, max_distance=22)
    if found:
        body, anchor = found
        spring.attach_endpoint(index, body, anchor)


def attach_pulley_if_near(pulley, point):
    found = find_attachment_body(point, max_distance=28)
    if found:
        body, anchor = found
        pulley.attach_to(body, anchor)
    else:
        pulley.detach()
        pulley.center = point


def refresh_rope_routes():
    pulleys = [obj for obj in scene_objects if isinstance(obj, Pulley)]
    for rope in (obj for obj in scene_objects if isinstance(obj, Rope)):
        possible = [route_rope_over_pulley(rope, pulley) for pulley in pulleys]
        valid = [route for route in possible if route is not None]
        rope.route = min(valid, key=len) if valid else None
        if getattr(rope, "_just_created", False):
            if rope.route:
                rope.rest_length = sum(rope.route[i].distance_to(rope.route[i + 1])
                                       for i in range(len(rope.route) - 1))
            rope._just_created = False


def rope_endpoint_at(point):
    # Check newest ropes first, and endpoints before rope segments.
    for obj in reversed(scene_objects):
        if isinstance(obj, Rope):
            endpoint = obj.endpoint_at(point)
            if endpoint is not None:
                return obj, endpoint
    return None


def object_at(point):
    # Pulley hinge has priority over its circular rim.
    for obj in reversed(scene_objects):
        if isinstance(obj, Pulley) and obj.hinge_hit(point):
            return obj
    for obj in reversed(scene_objects):
        if isinstance(obj, (Block, Wedge, Disk, Pulley)) and obj.contains(point):
            return obj
        if isinstance(obj, (Rope, Spring)):
            a, b = obj.start, obj.end
            ab = b - a
            if ab.length_squared():
                t = max(0, min(1, (pygame.Vector2(point) - a).dot(ab) / ab.length_squared()))
                if (a + t * ab).distance_to(point) < 8:
                    return obj
    return None


def set_selection(items):
    global selected_objects, selected_object
    selected_objects = list(dict.fromkeys(items))
    selected_object = selected_objects[0] if selected_objects else None


def object_bounds(obj):
    if isinstance(obj, Block):
        pts = obj.vertices()
    elif isinstance(obj, Wedge):
        pts = obj.vertices
    elif isinstance(obj, (Disk, Pulley)):
        c, r = obj.position, obj.radius
        return pygame.Rect(round(c.x-r), round(c.y-r), round(2*r), round(2*r))
    elif isinstance(obj, (Rope, Spring)):
        pts = [obj.start, obj.end]
    else:
        return pygame.Rect(0, 0, 0, 0)
    xs, ys = [p.x for p in pts], [p.y for p in pts]
    return pygame.Rect(round(min(xs)), round(min(ys)),
                       max(1, round(max(xs)-min(xs))),
                       max(1, round(max(ys)-min(ys))))


def group_selected():
    global next_group_id
    bodies = [o for o in selected_objects if isinstance(o, BODY_TYPES)]
    if len(bodies) < 2:
        return
    total = sum(b.mass for b in bodies)
    center = sum((b.position * b.mass for b in bodies), pygame.Vector2()) / total
    gid = next_group_id
    next_group_id += 1
    for body in bodies:
        body._group_id = gid
        body._group_offset = body.position - center
        body.angular_velocity = 0.0


def ungroup_selected():
    for body in selected_objects:
        if hasattr(body, "_group_id"):
            del body._group_id
            del body._group_offset


def move_selection(delta):
    moved = set()
    for obj in selected_objects:
        gid = getattr(obj, "_group_id", None)
        if gid is not None:
            if gid in moved:
                continue
            moved.add(gid)
            for member in scene_objects:
                if getattr(member, "_group_id", None) == gid:
                    member.move(delta)
        elif hasattr(obj, "move"):
            obj.move(delta)
        elif isinstance(obj, (Rope, Spring)):
            obj.start = obj.start + delta
            obj.end = obj.end + delta


def open_floor_properties():
    global property_object, property_fields, active_property_field, property_text
    property_object = floor
    property_fields = [("y", str(floor.y)), ("start_x", str(floor.start_x)),
                       ("end_x", str(floor.end_x)), ("friction", str(floor.friction)),
                       ("restitution", str(floor.restitution))]
    active_property_field = None
    property_text = ""


def delete_selected():
    global selected_object, selected_objects, property_object
    targets = list(selected_objects) if selected_objects else ([selected_object] if selected_object else [])
    if not targets:
        return
    for target in targets:
        for obj in list(scene_objects):
            if isinstance(obj, Pulley) and obj.hinge_body is target:
                obj.detach()
            elif isinstance(obj, (Rope, Spring)):
                if obj.start_anchor is not None and obj.start_anchor[0] is target:
                    obj.start = obj.start.copy()
                if obj.end_anchor is not None and obj.end_anchor[0] is target:
                    obj.end = obj.end.copy()
        if target in scene_objects:
            scene_objects.remove(target)
    selected_object = None
    selected_objects = []
    if property_object in targets:
        close_properties()
    refresh_rope_routes()


def property_list(obj):
    if isinstance(obj, Floor):
        return [("y", str(obj.y)), ("start_x", str(obj.start_x)),
                ("end_x", str(obj.end_x)), ("friction", str(obj.friction)),
                ("restitution", str(obj.restitution))]
    attrs = ("mass", "friction", "spring_constant", "radius",
             "width", "height", "angle")
    return [(name, str(getattr(obj, name))) for name in attrs if hasattr(obj, name)]


def open_properties(obj):
    global property_object, property_fields, active_property_field, property_text
    property_object = obj
    property_fields = property_list(obj)
    active_property_field = None
    property_text = ""


def close_properties():
    global property_object, property_fields, active_property_field, property_text
    property_object = None
    property_fields = []
    active_property_field = None
    property_text = ""


def draw_properties(surface):
    if property_object is None:
        return
    panel = pygame.Rect(350, 175, 410, 340)
    pygame.draw.rect(surface, (250, 250, 250), panel)
    pygame.draw.rect(surface, INK, panel, 2)
    surface.blit(font.render("Object properties", True, INK), (panel.x + 18, panel.y + 14))
    object_label = "Floor" if isinstance(property_object, Floor) else type(property_object).__name__
    surface.blit(small_font.render(
        f"Object: {object_label}", True, INK),
        (panel.x + 18, panel.y + 47))

    for i, (name, value) in enumerate(property_fields):
        row = pygame.Rect(panel.x + 18, panel.y + 80 + i * 34, 374, 28)
        focused = active_property_field == i
        pygame.draw.rect(surface, (225, 235, 245) if focused else (238, 238, 238), row)
        pygame.draw.rect(surface, ACTIVE_COLOR if focused else (170, 170, 170), row, 1)
        shown = property_text if focused else value
        surface.blit(small_font.render(
            f"{name.replace('_', ' ').title()}: {shown}", True, INK),
            (row.x + 8, row.y + 6))

    if isinstance(property_object, Pulley):
        mount = (f"Hinge attached to: {type(property_object.hinge_body).__name__}"
                 if property_object.hinge_body else "Hinge: free / world-mounted")
        surface.blit(small_font.render(mount, True, INK),
                     (panel.x + 18, panel.bottom - 48))

    surface.blit(tiny_font.render(
        "Click a value, type a number, Enter applies. Esc closes.",
        True, INK), (panel.x + 18, panel.bottom - 25))


def apply_property_edit():
    global active_property_field, property_text
    if active_property_field is None:
        return
    name, _ = property_fields[active_property_field]
    try:
        value = float(property_text)
        if name == "friction":
            valid = value >= 0
        elif name == "restitution":
            valid = 0 <= value <= 1
        elif name == "y":
            valid = 120 <= value <= HEIGHT - 20
        elif name == "start_x":
            valid = TOOLBAR_WIDTH <= value <= floor.end_x - 50
        elif name == "end_x":
            valid = floor.start_x + 50 <= value <= WIDTH
        else:
            valid = value > 0
        if valid:
            if name in ("start_x", "end_x"):
                value = int(value)
            setattr(property_object, name, value)
            property_fields[active_property_field] = (name, str(value))
    except ValueError:
        pass
    active_property_field = None
    property_text = ""


def draw_preview(surface):
    if not creating_object:
        return
    preview = make_object(active_tool, start_pos, current_pos)
    if preview:
        preview.draw(surface)
        if isinstance(preview, Wedge):
            label = small_font.render(f"{preview.angle_degrees():.1f} deg", True, INK)
            surface.blit(label, (round(preview.position.x + 10),
                                 round(preview.position.y - 20)))


running = True
while running:
    for event in pygame.event.get():
        if event.type == pygame.QUIT:
            running = False

        elif property_object is not None:
            if event.type == pygame.KEYDOWN:
                if event.key == pygame.K_ESCAPE:
                    close_properties()
                elif event.key == pygame.K_RETURN:
                    apply_property_edit()
                elif event.key == pygame.K_BACKSPACE:
                    property_text = property_text[:-1]
                elif event.unicode and (event.unicode.isdigit() or event.unicode in ".-"):
                    property_text += event.unicode
            elif event.type == pygame.MOUSEBUTTONDOWN and event.button == 1:
                panel = pygame.Rect(350, 175, 410, 340)
                for i in range(len(property_fields)):
                    row = pygame.Rect(panel.x + 18, panel.y + 80 + i * 34, 374, 28)
                    if row.collidepoint(event.pos):
                        active_property_field = i
                        property_text = property_fields[i][1]
                        break
                else:
                    if not panel.collidepoint(event.pos):
                        close_properties()
            continue

        elif event.type == pygame.KEYDOWN:
            if event.key in (pygame.K_DELETE, pygame.K_BACKSPACE):
                delete_selected()
            elif event.key == pygame.K_ESCAPE:
                set_selection([])

        elif event.type == pygame.MOUSEBUTTONDOWN and event.button == 1:
            if gravity_button.collidepoint(event.pos):
                gravity_enabled = not gravity_enabled
                continue
            if physics_button.collidepoint(event.pos):
                physics_running = not physics_running
                continue
            if delete_button.collidepoint(event.pos):
                delete_selected()
                continue
            if floor_button.collidepoint(event.pos):
                open_floor_properties()
                continue
            if group_button.collidepoint(event.pos):
                group_selected()
                continue
            if ungroup_button.collidepoint(event.pos):
                ungroup_selected()
                continue

            clicked_tool = next((name for name, rect in buttons.items()
                                 if rect.collidepoint(event.pos)), None)
            if clicked_tool:
                active_tool = clicked_tool
                if clicked_tool != "slingshot":
                    set_selection([])
                continue

            if event.pos[0] > TOOLBAR_WIDTH:
                if active_tool == "slingshot":
                    if isinstance(selected_object, BODY_TYPES):
                        launch_dragging = True
                        launch_start = selected_object.position.copy()
                        launch_pull = pygame.Vector2(event.pos)
                elif active_tool == "select":
                    mods = pygame.key.get_mods()
                    additive = bool(mods & (pygame.KMOD_SHIFT | pygame.KMOD_CTRL))
                    endpoint = rope_endpoint_at(event.pos)
                    if endpoint:
                        rope, index = endpoint
                        if rope not in selected_objects:
                            set_selection([rope])
                        dragging_rope_end = (rope, index)
                        rope.detach_endpoint(index)
                    else:
                        hit = object_at(event.pos)
                        if hit is None:
                            selection_start = pygame.Vector2(event.pos)
                            selection_end = selection_start.copy()
                            selection_rect_active = True
                            if not additive:
                                set_selection([])
                        else:
                            was_selected = hit in selected_objects
                            if additive:
                                items = list(selected_objects)
                                if was_selected:
                                    items.remove(hit)
                                else:
                                    items.append(hit)
                                set_selection(items)
                            elif not was_selected:
                                set_selection([hit])
                            if not (additive and was_selected):
                                last_mouse = pygame.Vector2(event.pos)
                                if len(selected_objects) == 1:
                                    selected_object = hit
                                    if isinstance(hit, Pulley) and hit.hinge_hit(event.pos):
                                        dragging_hinge = True
                                    elif isinstance(hit, Wedge):
                                        dragging_vertex = hit.vertex_at(event.pos)
                                        dragging_body = dragging_vertex is None
                                    elif isinstance(hit, (Block, Disk)):
                                        dragging_body = True
                                else:
                                    dragging_body = True
                else:
                    creating_object = True
                    start_pos = event.pos
                    current_pos = event.pos

        elif event.type == pygame.MOUSEBUTTONDOWN and event.button == 3:
            if abs(event.pos[1] - floor.y) <= 10 and event.pos[0] >= TOOLBAR_WIDTH:
                open_floor_properties()
                continue
            obj = object_at(event.pos)
            if obj is not None:
                set_selection([obj])
                open_properties(obj)

        elif event.type == pygame.MOUSEMOTION:
            if selection_rect_active:
                selection_end = pygame.Vector2(event.pos)
            elif creating_object:
                current_pos = event.pos
            elif launch_dragging:
                launch_pull = pygame.Vector2(event.pos)
            elif dragging_rope_end is not None:
                rope, index = dragging_rope_end
                if index == 0:
                    rope.start = event.pos
                else:
                    rope.end = event.pos
            elif dragging_hinge and isinstance(selected_object, Pulley):
                selected_object.detach()
                selected_object.center = event.pos
            elif dragging_vertex is not None and isinstance(selected_object, Wedge):
                selected_object.set_vertex_world(dragging_vertex, event.pos)
            elif dragging_body and selected_object is not None and last_mouse is not None:
                delta = pygame.Vector2(event.pos) - last_mouse
                move_selection(delta)
                last_mouse = pygame.Vector2(event.pos)

        elif event.type == pygame.MOUSEBUTTONUP and event.button == 1:
            if selection_rect_active:
                rect = pygame.Rect(int(selection_start.x), int(selection_start.y),
                                   int(selection_end.x - selection_start.x),
                                   int(selection_end.y - selection_start.y)).normalize()
                if rect.width > 3 or rect.height > 3:
                    hits = [obj for obj in scene_objects if object_bounds(obj).colliderect(rect)]
                    set_selection(hits)
                selection_rect_active = False
                selection_start = selection_end = None

            if launch_dragging and isinstance(selected_object, BODY_TYPES):
                # Slingshot calibration: 40 screen pixels of pull = 1 m/s.
                pull = launch_start - pygame.Vector2(event.pos)
                selected_object.velocity = pull / 40.0
                selected_object.angular_velocity = 0.0
                selected_object.acceleration.update(0, 0)
                physics_running = True
                launch_dragging = False
                launch_start = launch_pull = None

            if creating_object:
                obj = make_object(active_tool, start_pos, event.pos)
                if obj is not None:
                    scene_objects.append(obj)
                    if isinstance(obj, Pulley):
                        attach_pulley_if_near(obj, start_pos)
                    elif isinstance(obj, Rope):
                        attach_rope_end_if_near(obj, 0)
                        attach_rope_end_if_near(obj, 1)
                    elif isinstance(obj, Spring):
                        attach_spring_end_if_near(obj, 0)
                        attach_spring_end_if_near(obj, 1)
                creating_object = False

            if dragging_rope_end is not None:
                rope, index = dragging_rope_end
                attach_rope_end_if_near(rope, index)
                dragging_rope_end = None

            if dragging_hinge and isinstance(selected_object, Pulley):
                attach_pulley_if_near(selected_object, selected_object.center)
                dragging_hinge = False

            dragging_vertex = None
            dragging_body = False
            last_mouse = None
            refresh_rope_routes()

        elif event.type == pygame.MOUSEWHEEL:
            if selected_object is not None and isinstance(
                selected_object, (Block, Wedge, Disk, Pulley)
            ):
                step = 15 if pygame.key.get_mods() & pygame.KMOD_SHIFT else 5
                selected_object.rotate(event.y * step)
                refresh_rope_routes()

    if physics_running:
        dt = clock.get_time() / 1000.0
        step_bodies(scene_objects, dt, gravity_enabled, floor.y,
                    floor.friction, floor.restitution,
                    floor.start_x, floor.end_x)

    screen.fill(BACKGROUND)
    draw_grid(screen)
    floor.draw(screen)

    # Draw bodies and mechanical elements first.
    for obj in scene_objects:
        if not isinstance(obj, Rope):
            obj.draw(screen, obj in selected_objects)

    # Routes update as bodies/pulleys move.
    refresh_rope_routes()
    for obj in scene_objects:
        if isinstance(obj, Rope):
            obj.draw(screen, obj in selected_objects)

    # Always-visible geometry annotations and live vectors for every dynamic body.
    for body in scene_objects:
        if not isinstance(body, BODY_TYPES):
            continue
        origin = body.position
        vx, vy = body.velocity.x, body.velocity.y
        ax, ay = body.acceleration.x, body.acceleration.y
        # Keep arrows readable without hiding their numerical values.
        draw_vector_arrow(screen, origin, (vx, -vy),
                          (35, 105, 210), scale=16.0, width=2)
        draw_vector_arrow(screen, origin, (ax, -ay),
                          (205, 65, 55), scale=2.0, width=2)
        value = tiny_font.render(f"v=({vx:.2f}, {vy:.2f}) m/s", True, (25, 85, 175))
        screen.blit(value, (round(origin.x + 9), round(origin.y + 9)))
        value = tiny_font.render(f"a=({ax:.2f}, {ay:.2f}) m/s²", True, (175, 55, 45))
        screen.blit(value, (round(origin.x + 9), round(origin.y + 22)))
        if isinstance(body, Wedge):
            angle_label = small_font.render(
                f"{body.angle_degrees():.1f}°", True, (110, 65, 155))
            bounds = body.vertices
            label_pos = (round(min(v.x for v in bounds) + 5),
                         round(min(v.y for v in bounds) - 20))
            screen.blit(angle_label, label_pos)

    # Slingshot preview: arrow points in the direction the body will travel.
    if launch_dragging and launch_start is not None and launch_pull is not None:
        launch_vector = launch_start - launch_pull
        draw_vector_arrow(screen, launch_start, launch_vector,
                          (35, 155, 90), scale=1.0, width=3)
        angle = math.degrees(math.atan2(-launch_vector.y, launch_vector.x))
        speed = launch_vector.length() / 40.0
        label = small_font.render(
            f"{speed:.1f} m/s  |  {angle:.1f} deg", True, (20, 110, 65))
        screen.blit(label, (round(launch_start.x + 15), round(launch_start.y - 28)))

    if selection_rect_active and selection_start is not None and selection_end is not None:
        rect = pygame.Rect(int(selection_start.x), int(selection_start.y),
                           int(selection_end.x - selection_start.x),
                           int(selection_end.y - selection_start.y))
        rect.normalize()  # normalize() mutates the Rect and returns None
        pygame.draw.rect(screen, (55, 125, 210), rect, 1)
        overlay = pygame.Surface((max(1, rect.width), max(1, rect.height)), pygame.SRCALPHA)
        overlay.fill((55, 125, 210, 28))
        screen.blit(overlay, rect.topleft)

    draw_gravity_indicator(screen, font, gravity_enabled)
    draw_toolbar(screen)
    draw_preview(screen)
    draw_properties(screen)

    pygame.display.flip()
    clock.tick(FPS)

pygame.quit()
sys.exit()
