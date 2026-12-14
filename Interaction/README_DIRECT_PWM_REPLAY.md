# Recorded push playback with direct PWM

The 356 g replay mode runs the recorded force reference and force PI on the Raspberry Pi. KID still supplies synchronized force estimates on the Pi. The FC runs the local roll PD and replaces the roll contribution to the motor mix at the stabilizer rate. Height, yaw, pitch and the existing flight supervisor remain under the normal controller.

## Mission settings

Select the separate [LB12 356 g replay mission](https://github.com/flslab/lightbender/blob/master/Interaction/SFL/model_push_direct_pwm_replay_lb12.yaml). The example below shows the settings that select direct PWM within the LB12 KID `level_coast` mission.

```yaml
Interaction:
  config:
    behavior: level_coast
    detection_method: model
    wrench_interaction_profile: level_coast
    level_coast:
      push_mass_emulation: true
      translation_horizontal_only: true
      coast_command_mode: scurve
      push_force_rendering:
        max_force_n: 0.607
        max_tilt_deg: 20.0
      direct_pwm_replay:
        profile: slide10_push1
        torque_to_pwm_ratio: 5.2481  # Normalized motor ratio per N·m near hover.
        trim_nm: 0.0
    wrench_interaction:
      force_estimator: specific_force
      firmware_auto_brake:
        impulse_stop:
          mass_kg: 0.356  # Retain the mission's other impulse_stop settings.
```

Choose `slide10_push1`, `slide10_push2` or `slide10_push3`. The package contains the raw projected KID points for all three traces. Each replay clock starts on the first accepted KID sample after the existing contact gate. The recorded rise before archived contact confirmation is part of the prescribed waveform, so a physical reproduction of Gazebo timing requires an independently synchronized pusher. The third trace exceeds the available opposing thrust over much of its short push.

The FC must report `pushRender.pwmVersion=1`. The controller configures the ordinary `pushRender` mass, force and tilt limits through the existing pre-arm setup. The Pi then disables the PWM feature, writes and confirms calibration, and enables its replay path. Valid motor ratios are normalized from 0 to 1. `torque_to_pwm_ratio` is in `(0, 22.22222]` per N·m and `trim_nm` is in `[-0.015, 0.015]` N·m.

## LB12 bench calibration

The bench sweep applied the same 16-bit PWM to all four motors and measured their total thrust. In `FLS_PWM_Thrust`, the cubic in `Sheet1!C15:F15` maps total thrust in newtons to raw PWM counts. At the 170 g mission hover thrust of 1.6677 N, the fit gives 33,156 counts and a slope of 12,897.6 counts/N. For the equal-and-opposite roll mix, divide that slope by `65535 × 0.0375 m` to get `5.2481` normalized motor ratio per N·m. The factor of four is already included in the measured total thrust. [Bench data and cubic fit](https://docs.google.com/spreadsheets/d/1LfKsosYOwcFFnfiw5R-MTWTom-mAHqYE2iMFcYd0AvY/edit#gid=0)

The value uses the 37.5 mm CAD roll arm and linearizes the static fit near hover. The sheet has no usable voltage readings. The mission uses zero torque trim pending a measurement of airframe imbalance.

## Runtime

The existing `level_coast` loop locks the world push axis at contact onset. This implementation accepts directions within 10° of body ±Y. The Pi updates its force PI only for new valid KID samples. It interpolates the archived motion implied by the measured 178 g reference force, uses the existing causal 12 ms rising-acceleration lead, and caps the opposing command at 0.607 N or the mission limit, whichever is smaller. A telemetry sample older than 40 ms, an invalid force estimate, replay completion, or departure from the roll envelope ends replay for that contact. During contact the Pi then sends the ordinary level-height command. The FC also expires the overlay 50 ms after the last accepted packet if the Pi or link stops. Release hands ownership to the mission's existing S-curve flow.

The Python sender is `Interaction.direct_pwm_replay.send(cf, direction, height, thrust_n, session, sequence)`. The runtime calls it on the Generic Commander port, channel 0, using little-endian `<BffffHH>`. The first byte is 12, the four floats are world direction X and Y, height in meters and opposing thrust in newtons, and the last two fields are the nonzero contact generation and sequence numbers. Each contact starts a new generation. `wrench_observer` includes the Pi replay state, reference force, projected KID force and commanded opposition. `PUSH_PWM` logs FC activation, limiting, session, sequence, target, requested torque and applied PWM differential every 20 ms.
