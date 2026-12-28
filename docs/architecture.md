English · [한국어](architecture_KO.md)

# Architecture

```mermaid
flowchart LR
  J["controllers<br/>(srf-control)"] -- "position" --> C["OpenArmControl"] --> W["OpenArmDevice::write<br/>E-STOP → limits → speed"]
  W -- "send()" --> S["SimulatedOpenArm"]
  E["E-STOP node"] -- "e_stop(level)" --> W
  S -- "state()" --> C
```

## The way of a target

The control loop calls `write(target, time)` at 100 Hz.

1. **E-STOP**: while it is on, a target changes nothing. While the torque is off, the order to let go is sent again every 0.5 s: a motor that was unplugged and plugged in may have its torque.
2. **Limits**: cut to the range of the URDF.
3. **Speed**: however far the target is, the arm walks to it at `max_speed` (1 rad/s, fingers 0.1 m/s). A loop that stood still makes no step longer than 0.05 s.

4. **Lead**: the target of a joint is never more than 0.3 rad ahead of the measured place (not the grippers, they press). An arm that somebody held back does not shoot off when it is let go.

Nothing is sent to a joint that has not told where it is, and its first target starts at the measured place. The other joints go on. When the connection breaks the targets are forgotten: the arms stay where they are when it is back, until a new target comes.

## E-STOP

`ReleaseTorque` beats `HoldTorque`, not the other way round: holding does not give back a torque that was let go.

The target of `HoldTorque` is not the measured pose. An arm stands under its target because of its weight, so with the measured pose as the target it would sag by that much once more. It keeps the target it had, but no farther than 0.15 rad from the measured place: an arm that something holds back does not push harder than that. A gripper keeps the width it was told, so it does not drop what it holds.

After the reset a joint waits for a target that **changes after it had stayed the same for 0.5 s**. Commands that were already coming in do not move the arm. Arms that fell cannot be reset while one of their motors is silent: its torque would not come back.

`send()` and `send_torque()` are called under one lock. No old target slips out after `e_stop()` returned.

## A new device

Derive from `OpenArmDevice` and write `state()`, `send()`, `send_torque()` and the connection. The rules above come with it.

- None of the three may wait for the bus: the E-STOP goes through them.
- `state()` gives NaN for a motor from the moment it is silent until it has told its place anew.

Open before real arms: a trajectory that is faster than `max_speed` is slowed joint by joint, so the hand leaves the planned way. It has to be refused instead.
