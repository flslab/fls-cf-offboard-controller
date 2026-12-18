"""Virtual sliding object and release-distance request for KID level coast."""
import math

from Interaction.position_handoff import handoff_enabled

IMPULSE_MAX_SAMPLE_GAP_S = .05
IMPULSE_EDGE_PERIOD_MS = 100
IMPULSE_EDGE_WAIT_S = 3 * IMPULSE_EDGE_PERIOD_MS / 1000
GRAVITY_M_S2 = 9.81


def configuration(mission):
    interaction = (mission or {}).get('Interaction') or {}
    config = interaction.get('config') or {}
    wrench = config.get('wrench_interaction') or {}
    brake = wrench.get('firmware_auto_brake') or {}
    options = brake.get('impulse_stop')
    if options is None:
        return None
    profile = brake.get('analytic_profile', {})
    if (not isinstance(options, dict) or config.get('detection_method') != 'model'
            or wrench.get('force_estimator') != 'specific_force'
            or config.get('level_coast', {}).get('coast_command_mode') != 'scurve'
            or not handoff_enabled(config) or not (mission or {}).get('boundary_limits')
            or not brake.get('enabled') or brake.get('mode') != 'scurve'
            or brake.get('stop_distance_m', 0) != 0
            or profile.get('shape') != 'velocity_scurve' or profile.get('execution') != 'attitude'
            or not profile.get('response_compensation') or not profile.get('position_tracking_bandwidth')
            or profile.get('handoff') != 'curve_endpoint_forward'
            or profile.get('state_matched_start') or profile.get('friction_from_interaction')):
        raise ValueError('impulse_stop requires KID specific force and compensated S-curve distance tracking')
    level = config.get('level_coast') or {}
    if level.get('command_mode') == 'admittance':
        # Use the requested mass even when a light object uses ZT during contact.
        settings = level.get('admittance')
        grams = settings.get('target_mass_g') if isinstance(settings, dict) else None
        if type(grams) is not int or not 10 <= grams <= 10000:
            raise ValueError('impulse_stop requires admittance.target_mass_g in 10–10000 whole grams')
        options = dict(options, mass_kg=grams / 1000.)
    uses_mu = 'friction_mu' in options
    if uses_mu and 'friction_decel_m_s2' in options:
        raise ValueError('impulse_stop requires exactly one of friction_mu and friction_decel_m_s2')
    friction_key = 'friction_mu' if uses_mu else 'friction_decel_m_s2'
    friction_scale = GRAVITY_M_S2 if uses_mu else 1.
    friction_limits = (0.05 / friction_scale, 10 / friction_scale)
    limits = {'mass_kg': (0.01, 10), friction_key: friction_limits,
              'max_distance_m': (0.01, 2), 'boundary_margin_m': (0.05, 1)}
    for key, (lower, upper) in limits.items():
        value = options.get(key)
        if (type(value) not in (int, float) or not math.isfinite(value)
                or not lower <= value <= upper):
            raise ValueError(f'impulse_stop.{key} must be in [{lower}, {upper}]')
    if type(options.get('endpoint_tracking', False)) is not bool:
        raise ValueError('impulse_stop.endpoint_tracking must be boolean')
    drag = options.get('air_drag_kg_per_m', 0.)
    if type(drag) not in (int, float) or not math.isfinite(drag) or not 0 <= drag <= 10:
        raise ValueError('impulse_stop.air_drag_kg_per_m must be in [0, 10]')
    if uses_mu:
        options = options.copy()
        options['friction_decel_m_s2'] = options.pop('friction_mu') * GRAVITY_M_S2
    return options


def apply_push_mass_emulation(mission):
    """Resolve the contact policy before logging and grounded preparation."""
    config = mission.get('Interaction', {}).get('config', {})
    level = config.get('level_coast') or {}
    enabled = level.get('push_mass_emulation', False)
    if type(enabled) is not bool:
        raise ValueError('level_coast.push_mass_emulation must be boolean')
    if not enabled:
        return
    if (config.get('behavior') != 'level_coast'
            or level.get('coasting_enabled', True) is not True
            or level.get('translation_horizontal_only', True) is not True):
        raise ValueError('push_mass_emulation requires horizontal level_coast with coasting enabled')
    impulse = configuration(mission)
    if impulse is None:
        raise ValueError('push_mass_emulation requires firmware_auto_brake.impulse_stop')
    airframe_mass = config['wrench_interaction'].get('mass')
    if type(airframe_mass) not in (int, float) or not math.isfinite(airframe_mass) or airframe_mass <= 0:
        raise ValueError('push_mass_emulation requires a positive wrench_interaction.mass')
    render = level.pop('push_force_rendering', None)
    if render is None:
        render = {}
    if not isinstance(render, dict) or render.get('airframe_mass_kg', airframe_mass) != airframe_mass:
        raise ValueError('push_mass_emulation requires matching observer and push-render airframe masses')
    added_mass = impulse['mass_kg'] - airframe_mass
    level['command_mode'] = 'position' if added_mass < 0 else 'orientation'
    if added_mass > 0:
        from Interaction.push_force_rendering import configuration as render_configuration
        level['push_force_rendering'] = {
            **render, 'airframe_mass_kg': airframe_mass, 'inertia_kg': added_mass,
            'constant_force_n': 0., 'stiffness_n_m': 0., 'damping_n_s_m': 0.,
        }
        render_configuration(level)


def virtual_stop(speed, mass, friction, air_drag):
    """Integrate dv/dt = -friction - (air_drag/mass) * v**2 to rest."""
    distance = speed * speed / (2 * friction)
    duration = speed / friction
    drag_ratio = air_drag / mass * speed * speed / friction
    if drag_ratio > 0:
        root = math.sqrt(drag_ratio)
        distance *= math.log1p(drag_ratio) / drag_ratio
        duration *= math.atan(root) / root
    return distance, duration


class ImpulseStop:
    def __init__(self, options, max_gap_s):
        self.options = options
        self.max_gap_s = max_gap_s
        self.begin()

    def begin(self):
        self.impulse = [0., 0.]
        self.last = None
        self.intervals = 0
        self.incomplete = False
        self.motion_direction = None

    def start_motion(self, position, velocity, direction):
        """Seed the in-contact inertial reference at confirmed contact."""
        self.motion_origin = tuple(map(float, position[:2]))
        self.motion_direction = tuple(map(float, direction))
        self.motion_speed = sum(float(v) * d for v, d in zip(velocity, self.motion_direction))
        self.motion_distance = 0.

    def motion_reference(self, time_s):
        if (self.motion_direction is None or self.last is None or self.incomplete
                or time_s is None or not 0 <= time_s - self.last[0] <= self.max_gap_s):
            return None
        return (
            tuple(p + d * self.motion_distance for p, d in zip(self.motion_origin, self.motion_direction)),
            tuple(d * self.motion_speed for d in self.motion_direction),
        )

    def motion_assist_acceleration(self, time_s, airframe_mass):
        """Compute additional world XY acceleration from the accepted force sample."""
        if (self.motion_direction is None or self.last is None or self.incomplete
                or self.last[0] != time_s):
            return None
        along_force = sum(f * d for f, d in zip(self.last[1], self.motion_direction))
        assist = along_force * (1. / self.options['mass_kg'] - 1. / airframe_mass)
        return tuple(d * assist for d in self.motion_direction)

    def sample(self, time_s, force):
        force_xy = tuple(map(float, force[:2]))
        if time_s is None or not math.isfinite(time_s) or not all(map(math.isfinite, force_xy)):
            return
        if self.last is not None:
            previous_time, previous_force = self.last
            dt = time_s - previous_time
            if dt <= 0:
                return
            if dt <= self.max_gap_s:
                for axis in range(2):
                    self.impulse[axis] += .5 * (previous_force[axis] + force_xy[axis]) * dt
                if self.motion_direction is not None and not self.incomplete:
                    mass = self.options['mass_kg']
                    a0 = sum(f * d for f, d in zip(previous_force, self.motion_direction)) / mass
                    a1 = sum(f * d for f, d in zip(force_xy, self.motion_direction)) / mass
                    # Integrate the same piecewise-linear force used for impulse.
                    self.motion_distance += self.motion_speed * dt + (2 * a0 + a1) * dt**2 / 6
                    self.motion_speed += .5 * (a0 + a1) * dt
                self.intervals += 1
            else:
                self.incomplete = True
        self.last = (time_s, force_xy)

    def request(self, direction, position, bounds, release_sample_time):
        if (direction is None or bounds is None or self.intervals == 0 or self.incomplete
                or release_sample_time is None
                or not 0 <= release_sample_time - self.last[0] <= self.max_gap_s):
            return None
        direction = tuple(map(float, direction))
        position = tuple(map(float, position))
        impulse = max(0., sum(float(value) * axis for value, axis in zip(self.impulse, direction)))
        mass = self.options['mass_kg']
        air_drag = self.options.get('air_drag_kg_per_m', 0.)
        speed = impulse / mass if self.motion_direction is None else max(0., self.motion_speed)
        raw_distance, virtual_duration = virtual_stop(
            speed, mass, self.options['friction_decel_m_s2'], air_drag)
        margin = self.options['boundary_margin_m']
        available = self.options['max_distance_m']
        limit_reason = 'configured_max_distance'
        for axis, component, coordinate in zip('xy', direction, position):
            lower, upper = bounds[axis + '_min'] + margin, bounds[axis + '_max'] - margin
            if not lower < coordinate < upper:
                available = 0.
                limit_reason = 'flight_boundary'
                break
            if abs(component) > 1e-6:
                clearance = ((upper if component > 0 else lower) - coordinate) / component
                if clearance < available:
                    available = clearance
                    limit_reason = 'flight_boundary'
        return {
            'impulse_ns': impulse, 'virtual_release_speed_m_s': speed,
            'virtual_distance_m': raw_distance, 'virtual_stop_time_s': virtual_duration,
            'air_drag_kg_per_m': air_drag, 'stop_distance_m': min(raw_distance, available),
            'stop_limit_m': available, 'stop_heading_rad': math.atan2(direction[1], direction[0]),
            'pi_distance_limited': raw_distance > available,
            'pi_distance_limit_reason': limit_reason if raw_distance > available else None,
        }


def log_groups(mission):
    options = configuration(mission)
    if options is None:
        return {}
    fields = {
        'session': 'uint32_t', 'seq': 'uint16_t', 'active': 'uint8_t',
        'clamp': 'uint8_t', 'requested': 'float', 'planned': 'float', 'duration': 'float',
    }
    groups = {'IMPULSE_STOP': {'log_period_ms': 100, **{
        'prImp.' + key: {'type': kind, 'data': []} for key, kind in fields.items()
    }}}

    if options.get('endpoint_tracking'):
        edge_fields = {
            'session': 'uint32_t', 'seq': 'uint16_t', 'postMs': 'uint16_t',
            'impAlong': 'float', 'impCross': 'float', 'impTarget': 'float',
            'impSpeed': 'uint16_t', 'impPeak': 'uint16_t', 'impStatus': 'uint8_t',
            'impValid': 'uint8_t',
        }
        groups['IMPULSE_EDGE'] = {'log_period_ms': IMPULSE_EDGE_PERIOD_MS, **{
            'prTerm.' + key: {'type': kind, 'data': []} for key, kind in edge_fields.items()
        }}
    return groups
