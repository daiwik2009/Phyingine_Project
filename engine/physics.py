"""Deterministic 2-D rigid-body stepper for Phyngine.

Positions/collision geometry are in screen pixels. Linear velocity is m/s,
acceleration is m/s^2, angles are radians internally for angular velocity.
The integrator uses fixed-size substeps and impulse-based contacts.
"""
import math
import pygame
from .equations import G, PIXELS_PER_METRE
from .objects import Block, Wedge, Disk, Pulley, Spring, Rope

BODY_TYPES = (Block, Wedge, Disk, Pulley)
RESTITUTION = 0.18
POSITION_SLOP = 0.35
POSITION_PERCENT = 0.72


def _vertices(body):
    return body.vertices() if isinstance(body, Block) else body.vertices


def _inertia(body):
    """Approximate moment of inertia in kg m^2 (uniform-density shapes)."""
    ppm = PIXELS_PER_METRE
    if isinstance(body, (Disk, Pulley)):
        r = body.radius / ppm
        return max(1e-6, 0.5 * body.mass * r * r)
    if isinstance(body, Block):
        w, h = body.width / ppm, body.height / ppm
        return max(1e-6, body.mass * (w*w + h*h) / 12)
    pts = [p / ppm for p in body.vertices_local]
    # Triangle's area-moment approximation around its centroid.
    vals = [p.length_squared() for p in pts]
    return max(1e-6, body.mass * sum(vals) / 12)


def _inv_mass(body):
    return 1.0 / body.mass if body.mass > 0 else 0.0


def _inv_inertia(body):
    return 1.0 / _inertia(body) if body.mass > 0 else 0.0


def _axes(poly):
    out = []
    for i, p in enumerate(poly):
        edge = poly[(i + 1) % len(poly)] - p
        if edge.length_squared() > 1e-10:
            out.append(pygame.Vector2(-edge.y, edge.x).normalize())
    return out


def _project(poly, axis):
    dots = [p.dot(axis) for p in poly]
    return min(dots), max(dots)


def _support(poly, direction):
    return max(poly, key=lambda p: p.dot(direction))


def _poly_poly(a, b):
    pa, pb = _vertices(a), _vertices(b)
    smallest, normal = float('inf'), None
    for axis in _axes(pa) + _axes(pb):
        amin, amax = _project(pa, axis)
        bmin, bmax = _project(pb, axis)
        overlap = min(amax, bmax) - max(amin, bmin)
        if overlap <= 0:
            return None
        if overlap < smallest:
            smallest, normal = overlap, axis
    if (b.position - a.position).dot(normal) < 0:
        normal = -normal
    point = (_support(pa, normal) + _support(pb, -normal)) * 0.5
    return normal, point, smallest


def _circle_circle(a, b):
    delta = b.position - a.position
    dist = delta.length()
    overlap = a.radius + b.radius - dist
    if overlap <= 0:
        return None
    normal = delta / dist if dist > 1e-8 else pygame.Vector2(1, 0)
    point = a.position + normal * (a.radius - overlap * 0.5)
    return normal, point, overlap


def _circle_poly(circle, polybody, flip=False):
    poly = _vertices(polybody)
    axes = _axes(poly)
    closest = min(poly, key=lambda p: p.distance_squared_to(circle.position))
    delta = closest - circle.position
    if delta.length_squared() > 1e-10:
        axes.append(delta.normalize())
    smallest, normal = float('inf'), None
    cmin, cmax = -circle.radius, circle.radius
    for axis in axes:
        pmin, pmax = _project(poly, axis)
        center = circle.position.dot(axis)
        cmin, cmax = center - circle.radius, center + circle.radius
        overlap = min(pmax, cmax) - max(pmin, cmin)
        if overlap <= 0:
            return None
        if overlap < smallest:
            smallest, normal = overlap, axis
    # normal must point from circle to polygon
    if (polybody.position - circle.position).dot(normal) < 0:
        normal = -normal
    point = circle.position + normal * (circle.radius - smallest * 0.5)
    if flip:
        normal = -normal
    return normal, point, smallest


def collide(a, b):
    ac, bc = isinstance(a, (Disk, Pulley)), isinstance(b, (Disk, Pulley))
    if ac and bc:
        return _circle_circle(a, b)
    if ac:
        return _circle_poly(a, b)
    if bc:
        return _circle_poly(b, a, True)
    return _poly_poly(a, b)


def _cross(a, b):
    return a.x * b.y - a.y * b.x


def _apply_contact_impulse(a, b, normal, point, penetration):
    ima, imb = _inv_mass(a), _inv_mass(b)
    iia, iib = _inv_inertia(a), _inv_inertia(b)
    total = ima + imb
    if total <= 0:
        return
    # Positional correction prevents bodies slowly sinking into one another.
    correction_mag = max(penetration - POSITION_SLOP, 0) * POSITION_PERCENT / total
    correction = normal * correction_mag
    a.position -= correction * ima
    b.position += correction * imb

    ra = (point - a.position) / PIXELS_PER_METRE
    rb = (point - b.position) / PIXELS_PER_METRE
    va = a.velocity + pygame.Vector2(-a.angular_velocity * ra.y,
                                     a.angular_velocity * ra.x)
    vb = b.velocity + pygame.Vector2(-b.angular_velocity * rb.y,
                                     b.angular_velocity * rb.x)
    rv = vb - va
    along = rv.dot(normal)
    if along > 0:
        return
    ra_cross = _cross(ra, normal)
    rb_cross = _cross(rb, normal)
    denom = total + ra_cross * ra_cross * iia + rb_cross * rb_cross * iib
    if denom <= 1e-10:
        return
    j = -(1 + RESTITUTION) * along / denom
    impulse = normal * j
    a.velocity -= impulse * ima
    b.velocity += impulse * imb
    a.angular_velocity -= _cross(ra, impulse) * iia
    b.angular_velocity += _cross(rb, impulse) * iib

    # Coulomb friction impulse, clamped by the normal impulse.
    va = a.velocity + pygame.Vector2(-a.angular_velocity * ra.y, a.angular_velocity * ra.x)
    vb = b.velocity + pygame.Vector2(-b.angular_velocity * rb.y, b.angular_velocity * rb.x)
    tangent = vb - va
    tangent -= normal * tangent.dot(normal)
    if tangent.length_squared() > 1e-10:
        tangent = tangent.normalize()
        rat, rbt = _cross(ra, tangent), _cross(rb, tangent)
        td = total + rat*rat*iia + rbt*rbt*iib
        jt = -((vb-va).dot(tangent)) / td if td else 0
        mu = math.sqrt(max(0, a.friction) * max(0, b.friction))
        jt = max(-j * mu, min(j * mu, jt))
        fi = tangent * jt
        a.velocity -= fi * ima
        b.velocity += fi * imb
        a.angular_velocity -= _cross(ra, fi) * iia
        b.angular_velocity += _cross(rb, fi) * iib


def _floor_contact(body, floor_y, floor_friction=0.65, floor_restitution=0.05,
                   floor_start_x=None, floor_end_x=None):
    """Resolve a body against a finite horizontal floor segment."""
    if isinstance(body, (Disk, Pulley)):
        left, right = body.position.x - body.radius, body.position.x + body.radius
        penetration = body.position.y + body.radius - floor_y
        point = pygame.Vector2(body.position.x, floor_y)
    else:
        verts = _vertices(body)
        left, right = min(v.x for v in verts), max(v.x for v in verts)
        lowest_y = max(v.y for v in verts)
        support = [v for v in verts if lowest_y - v.y < 1.0]
        penetration = lowest_y - floor_y
        point = pygame.Vector2(sum(v.x for v in support) / len(support), floor_y)
    if floor_start_x is not None and right < floor_start_x:
        return
    if floor_end_x is not None and left > floor_end_x:
        return
    if penetration <= 0:
        return

    # IMPORTANT: position is a property returning a new Vector2. Mutate a
    # local copy and assign it back; body.position.y -= penetration is a no-op.
    corrected = body.position.copy()
    corrected.y -= penetration
    body.position = corrected

    r = (point - body.position) / PIXELS_PER_METRE
    contact_v = body.velocity + pygame.Vector2(-body.angular_velocity * r.y,
                                                body.angular_velocity * r.x)
    if contact_v.y > 0.0:
        ii = _inv_inertia(body)
        lever = _cross(r, pygame.Vector2(0, 1))
        denom = _inv_mass(body) + lever * lever * ii
        j = (1.0 + max(0.0, min(1.0, floor_restitution))) * contact_v.y / denom if denom else 0.0
        impulse = pygame.Vector2(0, -j)
        body.velocity += impulse * _inv_mass(body)
        body.angular_velocity += _cross(r, impulse) * ii

    # Tangential contact impulse with a Coulomb friction limit.
    tangent_v = body.velocity.x - body.angular_velocity * r.y
    if abs(tangent_v) > 1e-8:
        ii = _inv_inertia(body)
        lever_t = _cross(r, pygame.Vector2(1, 0))
        denom_t = _inv_mass(body) + lever_t * lever_t * ii
        jt = -tangent_v / denom_t if denom_t else 0.0
        normal_impulse = max(0.0, body.mass * abs(contact_v.y))
        limit = max(0.0, floor_friction) * normal_impulse
        jt = max(-limit, min(limit, jt))
        friction_impulse = pygame.Vector2(jt, 0)
        body.velocity += friction_impulse * _inv_mass(body)
        body.angular_velocity += _cross(r, friction_impulse) * ii
    # Small resting-friction decay represents the normal support impulse that
    # exists even when the body is no longer moving into the floor.
    body.velocity.x *= max(0.0, 1.0 - max(0.0, floor_friction) * 0.8 / 240.0)


def _enforce_rigid_groups(bodies):
    """Keep grouped bodies welded together with a shared translational velocity.

    Groups are currently non-rotating rigid assemblies. This is intentionally
    explicit rather than pretending each member is an independent body.
    """
    groups = {}
    for body in bodies:
        gid = getattr(body, "_group_id", None)
        offset = getattr(body, "_group_offset", None)
        if gid is not None and offset is not None:
            groups.setdefault(gid, []).append((body, pygame.Vector2(offset)))
    for members in groups.values():
        total_mass = sum(b.mass for b, _ in members)
        if total_mass <= 0:
            continue
        center = sum(((b.position - off) * b.mass for b, off in members),
                     pygame.Vector2()) / total_mass
        velocity = sum((b.velocity * b.mass for b, _ in members),
                       pygame.Vector2()) / total_mass
        acceleration = sum((b.acceleration * b.mass for b, _ in members),
                           pygame.Vector2()) / total_mass
        for body, offset in members:
            body.position = center + offset
            body.velocity = velocity.copy()
            body.acceleration = acceleration.copy()
            body.angular_velocity = 0.0


def step_bodies(objects, dt, gravity_enabled=True, floor_y=None,
                floor_friction=0.65, floor_restitution=0.05,
                floor_start_x=None, floor_end_x=None):
    """Advance rigid bodies with fixed substeps, contacts and simple constraints."""
    bodies = [o for o in objects if isinstance(o, BODY_TYPES) and o.mass > 0
              and not (isinstance(o, Pulley) and o.hinge_body is not None)]
    if not bodies or dt <= 0:
        return
    frame_dt = min(float(dt), 1.0 / 20.0)
    steps = max(1, math.ceil(frame_dt / (1.0 / 240.0)))
    h = frame_dt / steps
    gravity = G if gravity_enabled else 0.0

    for _ in range(steps):
        forces = {body: pygame.Vector2(0, body.mass * gravity) for body in bodies}
        torques = {body: 0.0 for body in bodies}

        # Hooke springs: either end may be attached to a body; an unattached
        # endpoint is treated as a fixed world anchor. Both endpoints attached
        # produces the usual equal-and-opposite force pair.
        for spring in (o for o in objects if isinstance(o, Spring)):
            delta = spring.end - spring.start
            length = delta.length()
            if length < 1e-8:
                continue
            direction = delta / length
            extension_m = (length - spring.rest_length) / PIXELS_PER_METRE
            ba = spring.start_anchor[0] if spring.start_anchor else None
            bb = spring.end_anchor[0] if spring.end_anchor else None
            va = ba.velocity if ba in forces else pygame.Vector2()
            vb = bb.velocity if bb in forces else pygame.Vector2()
            force_n = spring.spring_constant * extension_m + spring.damping * (vb - va).dot(direction)
            force_n = max(-5000.0, min(5000.0, force_n))
            if ba in forces:
                f = direction * force_n
                forces[ba] += f
                anchor = spring.start
                r = (anchor - ba.position) / PIXELS_PER_METRE
                torques[ba] += _cross(r, f)
            if bb in forces:
                f = -direction * force_n
                forces[bb] += f
                anchor = spring.end
                r = (anchor - bb.position) / PIXELS_PER_METRE
                torques[bb] += _cross(r, f)

        for body in bodies:
            body.acceleration = forces[body] / body.mass
            body.velocity += body.acceleration * h
            body.angular_velocity += torques[body] * _inv_inertia(body) * h

        # Ideal inextensible ropes. An unattached endpoint is a fixed world
        # anchor; an attached endpoint follows its body. A rope pulls only when
        # taut, never pushes. Routed ropes use their polyline length over pulleys.
        for rope in (o for o in objects if isinstance(o, Rope)):
            ba = rope.start_anchor[0] if rope.start_anchor else None
            bb = rope.end_anchor[0] if rope.end_anchor else None
            if ba not in forces:
                ba = None
            if bb not in forces:
                bb = None
            if ba is None and bb is None:
                continue
            path = rope.route if rope.route and len(rope.route) >= 2 else [rope.start, rope.end]
            path_length = sum(path[i].distance_to(path[i + 1]) for i in range(len(path)-1))
            if path_length <= rope.rest_length or path_length < 1e-8:
                continue
            first_dir = (path[1] - path[0])
            last_dir = (path[-2] - path[-1])
            if first_dir.length_squared() < 1e-10 or last_dir.length_squared() < 1e-10:
                continue
            first_dir = first_dir.normalize()  # inward from start toward rope path
            last_dir = last_dir.normalize()    # inward from end toward rope path
            excess_px = path_length - rope.rest_length
            inv_a = _inv_mass(ba) if ba is not None else 0.0
            inv_b = _inv_mass(bb) if bb is not None else 0.0
            inv_total = inv_a + inv_b
            if inv_total <= 0:
                continue
            if ba is not None:
                ba.position = ba.position + first_dir * (excess_px * inv_a / inv_total)
            if bb is not None:
                bb.position = bb.position + last_dir * (excess_px * inv_b / inv_total)
            separating = 0.0
            if ba is not None:
                separating -= ba.velocity.dot(first_dir)
            if bb is not None:
                separating -= bb.velocity.dot(last_dir)
            if separating > 0:
                impulse = separating / inv_total
                if ba is not None:
                    ba.velocity += first_dir * (impulse * inv_a)
                if bb is not None:
                    bb.velocity += last_dir * (impulse * inv_b)

            # A free pulley in the rope path receives the equal-and-opposite
            # impulses at the two tangent contacts, so it can translate and spin.
            if rope.route:
                for pulley in (o for o in objects if isinstance(o, Pulley)):
                    if min((pt.distance_to(pulley.center) for pt in rope.route), default=1e9) > pulley.radius + 8:
                        continue
                    tension_impulse = impulse if separating > 0 else 0.0
                    if tension_impulse <= 0:
                        continue
                    contact_indices = [i for i, pt in enumerate(rope.route)
                                       if abs(pt.distance_to(pulley.center) - pulley.radius) < 7.0]
                    if len(contact_indices) < 2:
                        continue
                    ia, ib = min(contact_indices), max(contact_indices)
                    if ia == 0 or ib >= len(rope.route) - 1:
                        continue
                    tangent_a = (rope.route[ia + 1] - rope.route[ia - 1])
                    tangent_b = (rope.route[ib + 1] - rope.route[ib - 1])
                    if tangent_a.length_squared() < 1e-10 or tangent_b.length_squared() < 1e-10:
                        continue
                    tangent_a, tangent_b = tangent_a.normalize(), tangent_b.normalize()
                    # Rope pulls the pulley toward each free rope leg at its
                    # two tangent contacts. Contact impulses also create torque.
                    impulse_a = -tangent_a * tension_impulse
                    impulse_b = tangent_b * tension_impulse
                    if pulley.hinge_body is None:
                        pulley.velocity += (impulse_a + impulse_b) * _inv_mass(pulley)
                    ra = (rope.route[ia] - pulley.center) / PIXELS_PER_METRE
                    rb = (rope.route[ib] - pulley.center) / PIXELS_PER_METRE
                    pulley.angular_velocity += (_cross(ra, impulse_a) + _cross(rb, impulse_b)) * _inv_inertia(pulley)

        for body in bodies:
            body.position = body.position + body.velocity * (PIXELS_PER_METRE * h)
            body.angle = (body.angle + math.degrees(body.angular_velocity * h)) % 360
        for pulley in (o for o in objects if isinstance(o, Pulley) and o.hinge_body is not None):
            pulley.angle = (pulley.angle + math.degrees(pulley.angular_velocity * h)) % 360

        _enforce_rigid_groups(bodies)
        # Sequential impulse/contact passes stabilise stacks and floor support.
        for _pass in range(6):
            if floor_y is not None:
                for body in bodies:
                    _floor_contact(body, floor_y, floor_friction, floor_restitution,
                                   floor_start_x, floor_end_x)
            for i, a in enumerate(bodies):
                for b in bodies[i + 1:]:
                    contact = collide(a, b)
                    if contact:
                        _apply_contact_impulse(a, b, *contact)
            _enforce_rigid_groups(bodies)


def arrow_points(start, vector, scale=1.0):
    start, v = pygame.Vector2(start), pygame.Vector2(vector) * scale
    if v.length_squared() < 1:
        return None
    tip, direction = start + v, v.normalize()
    side = pygame.Vector2(-direction.y, direction.x)
    head = min(13.0, max(6.0, v.length() * 0.22))
    return start, tip, tip-direction*head+side*head*.55, tip-direction*head-side*head*.55


def draw_vector_arrow(surface, start, vector, color, scale=1.0, width=2):
    pts = arrow_points(start, vector, scale)
    if pts is None:
        return
    a, tip, left, right = pts
    pygame.draw.line(surface, color, a, tip, width)
    pygame.draw.line(surface, color, tip, left, width)
    pygame.draw.line(surface, color, tip, right, width)
