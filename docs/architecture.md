English · [한국어](architecture_KO.md)

# Architecture

```mermaid
flowchart LR
  J["controllers<br/>(srf-control)"] -- "position" --> C["OpenArmControl"] --> W["OpenArmBaseHardware::write<br/>E-STOP → limits → speed → guard"]
  W -- "send()" --> S["SimulatedOpenArmHardware"]
  W -- "send()" --> R["OpenArmHardware<br/>(real arms)"]
  E["E-STOP node"] -- "e_stop(level)" --> W
  S -- "state()" --> C
  R -- "state()" --> C
```

## The way of a target

The control loop calls `write(target, time)` at 100 Hz.

1. **Active and E-STOP**: before `activate()` nothing is sent. While the E-STOP is on, a target changes nothing. After `deactivate()` and `ReleaseTorque` the order to let go is sent again every 0.5 s: a motor that was unplugged and plugged in may have its torque.
2. **Limits**: cut to the range of the URDF. A joint that is a little outside (up to 0.2 rad, a sliding finger 10 mm) may stay there, but goes no further out.
3. **Speed**: however far the target is, the arm walks to it at `max_speed` (1 rad/s, fingers 0.1 m/s). A loop that stood still makes no step longer than 0.05 s.
4. **Lead**: the target of a joint is never more than 0.3 rad ahead of the measured place (not the grippers, they press). An arm that somebody held back does not shoot off when it is let go.
5. **Guard**: a function of the app (`set_guard`) sees what the motors would be told and where they are. When it gives a reason, that step is not sent and the device presses its own E-STOP with `HoldTorque`. `stopped_by()` and `diagnostics` tell the reason. After a reset it hears `fresh`: a new start.

Nothing is sent to a joint that has not told where it is, and its first target starts at the measured place. The other joints go on.

| What comes back | What it does |
|---|---|
| The whole connection | The targets are forgotten: the arms stay where they are until a new target comes |
| One motor, at most 0.2 rad from its last target | Goes on to its target |
| One motor, further away | It fell, or somebody moved it: it stays there until a new target comes. A gripper goes on to its target |
| A joint more than 0.2 rad (a sliding finger 10 mm) outside its limits | No joint that comes in gets its torque. Those that have it keep it. `trouble()` names the joint |

A joint "comes in" at `activate()`, when the connection is back, when it moved while it was silent, and after the reset of `ReleaseTorque`. Only then is it looked at whether it is far outside.

## A trajectory

The device slows a joint that is too fast, each on its own, and then the hand leaves the planned way. So `check_trajectory` looks at the whole goal first and gives the reason when it must not go: a wrong set of joints, a value that is not a number, beyond the limits, faster than `max_speed`, a first point at 0 s that is not where the arm is, a last point that does not stand still. The device does not call it: the app calls it in `refusal()` of its `srf_control::JointTrajectoryControllerNode`, and gives `OpenArmBaseHardware::held()` in `held()`: what the motors are told, not where the weight pulled the arm. It does not look for collisions. `stopped()` of that controller should give the reason while the device is not active or its E-STOP is on: without it the goal of an arm that stands still ends as reached.

## The real arms

`OpenArmHardware` has one CAN interface for each arm, motors 1 – 7 and 8 for the gripper, and one thread. **It has not been run on a real arm.** The tests run it against made-up motors on a socket pair.

- **Reading**: a motor speaks only when it is spoken to, so each is asked every 5 ms, a silent one every 100 ms. It is silent (NaN) after 50 ms without an answer, while it reports a fault, and for 1 s after another program commanded a motor on the same interface. A fault is not cleared here.
- **Switching on**: the control mode, the place where the motor is as its target, on, the same target again. So it cannot start with a target from earlier. This also happens when a motor went off by itself and answers again.
- **Letting go**: `deactivate()`, `ReleaseTorque`, `disconnect()` and `stop()` send "off", and the thread says it again to every motor that still answers "on". `disconnect()` waits for this 0.3 s at most.
- **An interface that is gone** is opened again every second. No order reaches the motors meanwhile, not the E-STOP either.
- **Bus-off**: after too many errors the adapter leaves the bus. Without `restart-ms` it stays off until the interface is set down and up. `trouble()` says so.
- With `torque = false` the motors are asked where they are, and an E-STOP with level 0 still tells them to go off.

## E-STOP

`ReleaseTorque` beats `HoldTorque`, not the other way round: holding does not give back a torque that was let go.

The target of `HoldTorque` is not the measured pose. An arm stands under its target because of its weight, so with the measured pose as the target it would sag by that much once more. It keeps the target it had, but no farther than 0.15 rad from the measured place: an arm that something holds back does not push harder than that. A gripper keeps the width it was told, so it does not drop what it holds.

After the reset a joint waits for a target that **changes after it had stayed the same for 0.5 s**. Commands that were already coming in do not move the arm. Arms that fell cannot be reset while one of their motors is silent: its torque would not come back. `activate()` follows the same two rules. While the device is not active, the reset gives no torque.

`send()`, `send_torque()` and `send_joint_torque()` are called under one lock. No old target slips out after `e_stop()` or `deactivate()` returned.

## A new device

Derive from `OpenArmBaseHardware` and write `state()`, `send()`, `send_torque()`, `send_joint_torque()` and the connection. The rules above come with it.

- None of the three may wait for the bus: the E-STOP goes through them.
- `state()` gives NaN for a motor from the moment it is silent until it has told its place anew.
