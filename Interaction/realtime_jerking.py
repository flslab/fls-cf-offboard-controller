"""Release-time Jerking duration for the paper's free-stop S-curve."""

from dataclasses import dataclass
import math


MIN_FIRMWARE_TAIL_S = 0.15
MAX_FIRMWARE_TAIL_S = 3.0
GRAVITY_M_S2 = 9.81
JERKING_ENTRY_SLOPE = 1.75
JERKING_TIME_MARGIN = 1.20


@dataclass(frozen=True)
class RealtimeJerking:
    max_deceleration_m_s2: float
    torque_limited_time_s: float = 0.0

    def at_release(self, velocity_xy, max_time_s):
        speed = math.hypot(*velocity_xy)
        if not math.isfinite(speed):
            raise ValueError('real-time Jerking requires finite horizontal release velocity')
        minimum = max(JERKING_ENTRY_SLOPE * speed / self.max_deceleration_m_s2,
                      self.torque_limited_time_s if speed > 0 else 0.0)
        requested = max(MIN_FIRMWARE_TAIL_S, JERKING_TIME_MARGIN * minimum)
        if requested > min(MAX_FIRMWARE_TAIL_S, max_time_s):
            raise RuntimeError(f'real-time Jerking duration {requested:.3f} s exceeds the configured limit')
        return {
            'pi_release_horizontal_speed_m_s': speed,
            'pi_minimum_jerking_s': minimum,
            'pi_requested_jerking_s': requested,
        }


def configure_realtime_jerking(setting, deceleration):
    if setting is False:
        return None
    if setting is True:
        return RealtimeJerking(deceleration)
    fields = {'mass_kg', 'max_total_thrust_n', 'tilt_limit_deg',
              'roll_inertia_kg_m2', 'pitch_inertia_kg_m2', 'tilt_torque_nm'}
    if not isinstance(setting, dict) or set(setting) != fields:
        raise ValueError('realtime_jerking must be boolean or contain ' + ', '.join(sorted(fields)))
    for key, value in setting.items():
        if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
            raise ValueError(f'realtime_jerking.{key} must be finite and positive')
    tilt = setting['tilt_limit_deg']
    thrust_per_mass = setting['max_total_thrust_n'] / setting['mass_kg']
    if tilt >= 90 or not math.isfinite(thrust_per_mass) or thrust_per_mass <= GRAVITY_M_S2:
        raise ValueError('realtime_jerking needs tilt below 90 degrees and enough total thrust for hover')
    cap = min(deceleration, GRAVITY_M_S2 * math.tan(math.radians(tilt)),
              math.sqrt(thrust_per_mass - GRAVITY_M_S2) * math.sqrt(thrust_per_mass + GRAVITY_M_S2))
    # Bound the angular acceleration of atan(A/g), for the forward
    # reference deceleration magnitude A(u) <= cap. 2.0736 and 8.135
    # bound the normalized first and second derivatives of A(u)/cap.
    ratio = cap / GRAVITY_M_S2
    angular_acceleration_bound = 8.135 * ratio + 2 * ratio * (2.0736 * ratio) ** 2
    inertia = max(setting['roll_inertia_kg_m2'], setting['pitch_inertia_kg_m2'])
    torque_time = math.sqrt(angular_acceleration_bound * inertia / setting['tilt_torque_nm'])
    return RealtimeJerking(cap, torque_time)
