import math
import sys
import pygame

from engine.objects import (
    Block, Wedge, Disk, Spring, Pulley, Rope, Floor,
    route_rope_over_pulley, draw_gravity_indicator,
)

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

TOOLS = ["select", "block", "wedge", "disk", "spring", "pulley", "rope"]
active_tool = "select"
scene_objects = []
selected_object = None
dragging_vertex = None
dragging_body = False
dragging_hinge = False
dragging_rope_end = None  # (rope, endpoint index)
last_mouse = None

gravity_enabled = True
GRAVITY = pygame.Vector2(0, 9.81)  # Scene setting only; dynamics come next.
floor = Floor(FLOOR_Y, TOOLBAR_WIDTH, WIDTH)

buttons = {
    name: pygame.Rect(15, 72 + i * 43, 120, 36)
    for i, name in enumerate(TOOLS)
}
gravity_button = pygame.Rect(15, 40, 120, 25)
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
    draw_button(surface, delete_button, "Delete selected", danger=True)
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


def delete_selected():
    global selected_object, property_object
    target = selected_object
    if target is None:
        return

    # Preserve world positions when a support body is deleted.
    for obj in scene_objects:
        if isinstance(obj, Pulley) and obj.hinge_body is target:
            obj.detach()
        elif isinstance(obj, Rope):
            if obj.start_anchor is not None and obj.start_anchor[0] is target:
                obj.detach_endpoint(0)
            if obj.end_anchor is not None and obj.end_anchor[0] is target:
                obj.detach_endpoint(1)

    if target in scene_objects:
        scene_objects.remove(target)
    selected_object = None
    if property_object is target:
        close_properties()
    refresh_rope_routes()


def property_list(obj):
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
    surface.blit(small_font.render(
        f"Object: {type(property_object).__name__}", True, INK),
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
        valid = value >= 0 if name == "friction" else value > 0
        if valid:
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
                selected_object = None

        elif event.type == pygame.MOUSEBUTTONDOWN and event.button == 1:
            if gravity_button.collidepoint(event.pos):
                gravity_enabled = not gravity_enabled
                continue
            if delete_button.collidepoint(event.pos):
                delete_selected()
                continue

            clicked_tool = next((name for name, rect in buttons.items()
                                 if rect.collidepoint(event.pos)), None)
            if clicked_tool:
                active_tool = clicked_tool
                selected_object = None
                continue

            if event.pos[0] > TOOLBAR_WIDTH:
                if active_tool == "select":
                    # Rope endpoints are handles and take priority over body selection.
                    endpoint = rope_endpoint_at(event.pos)
                    if endpoint:
                        rope, index = endpoint
                        selected_object = rope
                        dragging_rope_end = (rope, index)
                        if index == 0:
                            rope.detach_endpoint(0)
                        else:
                            rope.detach_endpoint(1)
                    else:
                        selected_object = object_at(event.pos)
                        last_mouse = pygame.Vector2(event.pos)

                        if isinstance(selected_object, Pulley) and selected_object.hinge_hit(event.pos):
                            dragging_hinge = True
                        elif isinstance(selected_object, Wedge):
                            dragging_vertex = selected_object.vertex_at(event.pos)
                            dragging_body = dragging_vertex is None
                        elif isinstance(selected_object, (Block, Disk)):
                            dragging_body = True
                else:
                    creating_object = True
                    start_pos = event.pos
                    current_pos = event.pos

        elif event.type == pygame.MOUSEBUTTONDOWN and event.button == 3:
            obj = object_at(event.pos)
            if obj is not None:
                selected_object = obj
                open_properties(obj)

        elif event.type == pygame.MOUSEMOTION:
            if creating_object:
                current_pos = event.pos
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
                selected_object.move(delta)
                last_mouse = pygame.Vector2(event.pos)

        elif event.type == pygame.MOUSEBUTTONUP and event.button == 1:
            if creating_object:
                obj = make_object(active_tool, start_pos, event.pos)
                if obj is not None:
                    scene_objects.append(obj)
                    if isinstance(obj, Pulley):
                        attach_pulley_if_near(obj, start_pos)
                    elif isinstance(obj, Rope):
                        attach_rope_end_if_near(obj, 0)
                        attach_rope_end_if_near(obj, 1)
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

    screen.fill(BACKGROUND)
    draw_grid(screen)
    floor.draw(screen)

    # Draw bodies and mechanical elements first.
    for obj in scene_objects:
        if not isinstance(obj, Rope):
            obj.draw(screen, obj is selected_object)

    # Routes update as bodies/pulleys move.
    refresh_rope_routes()
    for obj in scene_objects:
        if isinstance(obj, Rope):
            obj.draw(screen, obj is selected_object)

    if isinstance(selected_object, Wedge):
        label = small_font.render(
            f"Inclination: {selected_object.angle_degrees():.1f} deg", True, INK
        )
        screen.blit(label, (round(selected_object.position.x + 12),
                            round(selected_object.position.y - 30)))

    draw_gravity_indicator(screen, font, gravity_enabled)
    draw_toolbar(screen)
    draw_preview(screen)
    draw_properties(screen)

    pygame.display.flip()
    clock.tick(FPS)

pygame.quit()
sys.exit()
