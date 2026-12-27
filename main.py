import math
import sys
import pygame

from engine.objects import (
    Block, Wedge, Disk, Spring, Pulley, Rope, Floor,
    point_in_polygon, draw_gravity_indicator,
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
gravity_enabled = True
GRAVITY = pygame.Vector2(0, 9.81)  # Scene parameter; dynamics are not implemented yet.

floor = Floor(FLOOR_Y, TOOLBAR_WIDTH, WIDTH)
buttons = {
    name: pygame.Rect(15, 72 + i * 43, 120, 36)
    for i, name in enumerate(TOOLS)
}
gravity_button = pygame.Rect(15, 40, 120, 25)

creating_object = False
start_pos = current_pos = None

# Property dialog state: click a value row, type a number, press Enter.
property_object = None
property_values = []
property_fields = []
active_property_field = None
property_text = ""


def draw_grid(surface, spacing=30):
    for x in range(TOOLBAR_WIDTH, WIDTH, spacing):
        pygame.draw.line(surface, GRID_COLOR, (x, 0), (x, HEIGHT))
    for y in range(0, HEIGHT, spacing):
        pygame.draw.line(surface, GRID_COLOR, (TOOLBAR_WIDTH, y), (WIDTH, y))


def draw_button(surface, rect, label, selected=False):
    color = ACTIVE_COLOR if selected else BUTTON_COLOR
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
    current = tiny_font.render(f"Active: {active_tool.upper()}", True, WHITE)
    surface.blit(current, (15, HEIGHT - 30))


def make_object(tool, start, end):
    x1, y1 = start
    x2, y2 = end
    left, top = min(x1, x2), min(y1, y2)
    width, height = abs(x2 - x1), abs(y2 - y1)

    if tool == "block":
        return Block(left, top, max(width, 60 if width < 5 else width),
                     max(height, 40 if height < 5 else height))
    if tool == "wedge":
        return Wedge(left, top, max(width, 70), max(height, 50))
    if tool == "disk":
        return Disk(start, max(8, int(math.dist(start, end))))
    if tool == "spring":
        return Spring(start, end)
    if tool == "rope":
        return Rope(start, end)
    if tool == "pulley":
        return Pulley(start, max(8, int(math.dist(start, end))))
    return None


def object_at(pos):
    # Search backwards so the visually topmost object is selected first.
    for obj in reversed(scene_objects):
        if isinstance(obj, Wedge):
            if obj.vertex_at(pos) is not None or point_in_polygon(pos, obj.points()):
                return obj
        elif isinstance(obj, (Block, Disk, Pulley)):
            if obj.contains(pos):
                return obj
        elif isinstance(obj, (Rope, Spring)):
            segment = obj.end - obj.start
            if segment.length_squared() == 0:
                continue
            t = max(0, min(1, (pygame.Vector2(pos) - obj.start).dot(segment)
                           / segment.length_squared()))
            nearest = obj.start + t * segment
            if nearest.distance_to(pos) < 8:
                return obj
    return None


def snap_rope_to_pulleys(rope):
    # If either rope endpoint is released near a pulley, snap to its
    # nearest left/right tangent point. The rope remains a simple segment.
    for endpoint_name in ("start", "end"):
        endpoint = getattr(rope, endpoint_name)
        candidates = []
        for obj in scene_objects:
            if isinstance(obj, Pulley):
                for anchor in obj.rope_ends:
                    candidates.append(anchor)
        if candidates:
            nearest = min(candidates, key=lambda p: p.distance_to(endpoint))
            if nearest.distance_to(endpoint) <= 42:
                setattr(rope, endpoint_name, nearest.copy())


def property_list(obj):
    fields = []
    for attr in ("mass", "friction", "spring_constant", "radius", "width", "height"):
        if hasattr(obj, attr):
            fields.append((attr, str(getattr(obj, attr))))
    return fields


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
    panel = pygame.Rect(350, 190, 400, 300)
    pygame.draw.rect(surface, (250, 250, 250), panel)
    pygame.draw.rect(surface, INK, panel, 2)
    title = font.render("Object properties", True, INK)
    surface.blit(title, (panel.x + 18, panel.y + 15))
    surface.blit(small_font.render(
        f"Object: {type(property_object).__name__}", True, INK),
        (panel.x + 18, panel.y + 48))

    for i, (name, value) in enumerate(property_fields):
        row = pygame.Rect(panel.x + 18, panel.y + 82 + i * 34, 360, 28)
        focused = active_property_field == i
        pygame.draw.rect(surface, (225, 235, 245) if focused else (238, 238, 238), row)
        pygame.draw.rect(surface, ACTIVE_COLOR if focused else (170, 170, 170), row, 1)
        shown = property_text if focused else value
        label = small_font.render(f"{name.replace('_', ' ').title()}:  {shown}", True, INK)
        surface.blit(label, (row.x + 8, row.y + 6))

    hint = tiny_font.render("Click a value, type a number, Enter to apply. Esc closes.",
                            True, INK)
    surface.blit(hint, (panel.x + 18, panel.bottom - 27))


def draw_preview(surface):
    if not creating_object:
        return
    preview = make_object(active_tool, start_pos, current_pos)
    if preview:
        preview.draw(surface)
        if isinstance(preview, Wedge):
            angle = preview.angle_degrees()
            mid = sum(preview.vertices, pygame.Vector2()) / 3
            label = small_font.render(f"{angle:.1f}°", True, INK)
            surface.blit(label, (round(mid.x + 10), round(mid.y - 22)))


running = True
while running:
    for event in pygame.event.get():
        if event.type == pygame.QUIT:
            running = False

        elif property_object is not None:
            if event.type == pygame.KEYDOWN:
                if event.key == pygame.K_ESCAPE:
                    close_properties()
                elif event.key == pygame.K_RETURN and active_property_field is not None:
                    name, _ = property_fields[active_property_field]
                    try:
                        value = float(property_text)
                        if value > 0 or name == "friction":
                            setattr(property_object, name, value)
                            property_fields[active_property_field] = (name, str(value))
                    except ValueError:
                        pass
                    active_property_field = None
                    property_text = ""
                elif event.key == pygame.K_BACKSPACE:
                    property_text = property_text[:-1]
                elif event.unicode and (event.unicode.isdigit() or event.unicode in ".-"):
                    property_text += event.unicode
            elif event.type == pygame.MOUSEBUTTONDOWN and event.button == 1:
                panel = pygame.Rect(350, 190, 400, 300)
                for i in range(len(property_fields)):
                    row = pygame.Rect(panel.x + 18, panel.y + 82 + i * 34, 360, 28)
                    if row.collidepoint(event.pos):
                        active_property_field = i
                        property_text = property_fields[i][1]
                        break
                else:
                    if not panel.collidepoint(event.pos):
                        close_properties()
            continue

        elif event.type == pygame.MOUSEBUTTONDOWN and event.button == 1:
            if gravity_button.collidepoint(event.pos):
                gravity_enabled = not gravity_enabled
                continue

            clicked_tool = next((name for name, rect in buttons.items()
                                 if rect.collidepoint(event.pos)), None)
            if clicked_tool:
                active_tool = clicked_tool
                selected_object = None
                continue

            if event.pos[0] > TOOLBAR_WIDTH:
                if active_tool == "select":
                    selected_object = object_at(event.pos)
                    if isinstance(selected_object, Wedge):
                        dragging_vertex = selected_object.vertex_at(event.pos)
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
            elif dragging_vertex is not None and isinstance(selected_object, Wedge):
                selected_object.vertices[dragging_vertex] = pygame.Vector2(event.pos)

        elif event.type == pygame.MOUSEBUTTONUP and event.button == 1:
            if creating_object:
                end_pos = event.pos
                if start_pos[0] > TOOLBAR_WIDTH and end_pos[0] > TOOLBAR_WIDTH:
                    obj = make_object(active_tool, start_pos, end_pos)
                    if obj is not None:
                        scene_objects.append(obj)
                        if isinstance(obj, Rope):
                            snap_rope_to_pulleys(obj)
                creating_object = False
            dragging_vertex = None

    screen.fill(BACKGROUND)
    draw_grid(screen)
    floor.draw(screen)

    for obj in scene_objects:
        is_selected = obj is selected_object
        if isinstance(obj, Wedge):
            obj.draw(screen, is_selected,
                     dragging_vertex if is_selected else None)
            if is_selected:
                angle_label = small_font.render(
                    f"Inclination: {obj.angle_degrees():.1f}°", True, INK)
                screen.blit(angle_label, (obj.x + 8, obj.y - 22))
        else:
            obj.draw(screen, is_selected)

    draw_gravity_indicator(screen, font, gravity_enabled)
    draw_toolbar(screen)
    draw_preview(screen)
    draw_properties(screen)

    pygame.display.flip()
    clock.tick(FPS)

pygame.quit()
sys.exit()
