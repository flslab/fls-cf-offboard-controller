"""Opt-in FC terminal observer for the level-coast S-curve capture path."""

PARAMETER = 'hlCommander.pRelTermSh'

LOG_FIELDS = {
    'TERM_SHADOW': (20, (
        ('session', 'uint32_t'), ('seq', 'uint16_t'), ('sampleMs', 'uint16_t'),
        ('vx', 'int16_t'), ('vy', 'int16_t'), ('roll', 'int16_t'), ('pitch', 'int16_t'),
        ('posError', 'uint16_t'), ('rawRate', 'uint16_t'), ('filteredRate', 'uint16_t'),
        ('owner', 'uint8_t'), ('mask', 'uint8_t'),
    )),
    'TERM_CHECKS': (100, (
        ('session', 'uint32_t'), ('seq', 'uint16_t'), ('startUs', 'uint32_t'),
        ('dueMs', 'uint16_t'), ('speedAt', 'uint16_t'), ('posAt', 'uint16_t'),
        ('rawAt', 'uint16_t'), ('filteredAt', 'uint16_t'), ('dwellAt', 'uint16_t'),
        ('rawDwellAt', 'uint16_t'), ('filtDwellAt', 'uint16_t'),
    )),
    'TERM_EDGE': (100, (
        ('session', 'uint32_t'), ('seq', 'uint16_t'), ('holdMs', 'uint16_t'),
        ('preMs', 'uint16_t'), ('preSpeed', 'uint16_t'), ('preRoll', 'int16_t'),
        ('prePitch', 'int16_t'), ('preMask', 'uint8_t'),
        ('postMs', 'uint16_t'), ('postSpeed', 'uint16_t'), ('postRoll', 'int16_t'),
        ('postPitch', 'int16_t'), ('postMask', 'uint8_t'),
    )),
}


def requested(mission):
    config = ((mission or {}).get('Interaction') or {}).get('config') or {}
    wrench = config.get('wrench_interaction') or {}
    brake = wrench.get('firmware_auto_brake') or {}
    enabled = brake.get('terminal_shadow', False)
    if type(enabled) is not bool:
        raise ValueError('firmware_auto_brake.terminal_shadow must be boolean')
    if enabled:
        from Interaction.position_handoff import handoff_enabled

        level = config.get('level_coast') or {}
        profile = brake.get('analytic_profile') or {}
        if (not brake.get('enabled') or brake.get('mode') != 'scurve'
                or level.get('coast_command_mode') != 'scurve'
                or profile.get('shape') != 'velocity_scurve'
                or profile.get('execution') != 'attitude'
                or profile.get('feedback') != 'unified_vicon15'
                or not handoff_enabled(config)):
            raise ValueError('terminal_shadow requires the attitude velocity_scurve with '
                             'unified_vicon15 and level-coast Position Capture')
    return enabled


def log_groups(mission):
    if not requested(mission):
        return {}
    return {name: {'log_period_ms': period, **{
        'prTerm.' + key: {'type': kind, 'data': []} for key, kind in fields
    }} for name, (period, fields) in LOG_FIELDS.items()}
