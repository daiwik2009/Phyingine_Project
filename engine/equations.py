"""Reusable mechanics equations. SI units unless explicitly noted."""
import math

G = 9.81  # m/s^2
PIXELS_PER_METRE = 50.0

def weight(mass):
    return mass * G

def newton_second_law(force, mass):
    return force / mass

def projectile_components(speed, angle_radians):
    return (speed * math.cos(angle_radians),
            speed * math.sin(angle_radians))

def projectile_time_of_flight(vy, gravity=G):
    return 2 * vy / gravity

def projectile_max_height(vy, gravity=G):
    return (vy * vy) / (2 * gravity)

def projectile_range(vx, vy, gravity=G):
    return vx * projectile_time_of_flight(vy, gravity)

def kinetic_energy(mass, speed):
    return 0.5 * mass * speed * speed

def momentum(mass, speed):
    return mass * speed
