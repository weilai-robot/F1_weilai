# Joy Stick Module

## About the Joystick

[Logitech F710](https://www.logitechg.com/zh-cn/products/gamepads/f710-wireless-gamepad.940-000172.html?sp=1&searchclick=logi) joystick is used in the project.

## Joystick Settings

To view the joystick mapping settings, please refer to [jstest-gtk](https://github.com/Grumbel/jstest-gtk).

```bash
jstest-gtk
```

The default mapping is usually shown in the following figure, with red characters corresponding to the joystick buttons.

Press the RB key to wave your hand while in keep, stand, or walk_1eg states. In all states, you can press the START button to directly switch to the idle state.

Note: During simulation, first switch the robot to ZERO state, then click reset to make the robot stand, and then switch to walking mode.

![joy_map](joy_map.jpg "joy_map")

In `super_29`, hold **LB** and push the left stick forward past the dead zone. The forward target increases linearly from **0.30 m/s** to **0.60 m/s** as stick travel increases. Centering the stick sets the forward target to zero. Releasing **LB** sets all three targets to zero.

From `stand`, press **RT** once to run the timed `super_29` walk. By default the controller commands zero for 5 seconds, commands `rt_walk_conf.forward_speed` (default 0.60 m/s) forward for 5 seconds, then commands zero for 8 seconds and holds active-balancing zero-command stand in `super_29` (instead of automatically switching to open-loop `stand`). Release RT before triggering another run. Press **A** to return to `stand` or **START** to switch to `idle`.

From `stand`, press **LT** once to run the timed `super_29` in-place stepping flow: the controller waits at zero speed for `lt_jog_conf.wait_seconds` (default 5 s), steps in place with `run_mode=1` for `lt_jog_conf.jog_seconds` (default 5 s), then holds zero-command stand for `lt_jog_conf.settle_seconds` (default 8 s). This flow requires the 469D `6.5run` model; with the 468D `4651` model (no `run_mode` input) it is ignored with a warning. Release LT before triggering another run.

Status description:

-Idle state, no torque output from the joint

-Keep: Maintain the state, keep the joint in its current position

-Zero: Return to zero state, the joint returns to zero position

-Stand: In a standing position, the joints return to the standing position

-Walk_leg: Walking state, keeping the upper body still. At this point, hold down LB and push the left joystick to control the robot's walking, and push the right joystick to control the robot's turning

-Walk_leg_arm: Walking state, shoulder pitch follows the walking. At this point, hold down LB and push the left joystick to control the robot's walking, and push the right joystick to control the robot's turning

**Note: Due to the iterative update of the model, please use the walk_1eg_arm mode when controlling the movement of the real machine. Both modes can be used during simulation.**

