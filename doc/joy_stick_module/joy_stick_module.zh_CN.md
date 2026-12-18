# Joy Stick Module

## 关于手柄

工程中使用手柄型号为 [罗技 F710](https://www.logitechg.com/zh-cn/products/gamepads/f710-wireless-gamepad.940-000172.html?sp=1&searchclick=logi)。

## 手柄设置

查看手柄映射设置 [jstest-gtk](https://github.com/Grumbel/jstest-gtk)

```bash
jstest-gtk
```

默认映射通常如下图，红色字符对应手柄按键。

在 keep、stand、walk_leg状态下，按RB键可以挥手。所有状态下，都可以按START键直接切到idle状态。

注：仿真时，先将机器人切换至ZERO状态，然后点击 reset 让机器人站立，再切换至行走模式。

![joy_map](joy_map.jpg "joy_map")

在 `super_29` 中按住 **LB**，左摇杆越过死区向前推时，目标前进速度随推杆幅度从 **0.30 m/s** 线性增加到 **0.60 m/s**。摇杆回中时前进目标为零，松开 **LB** 时三轴目标均为零。

在 `stand` 下按一次 **RT**（右扳机）可运行 `super_29` 的定时前进流程。默认进入行走后先保持零指令 5 秒，再以 `rt_walk_conf.forward_speed`（默认 0.60 m/s）前进 5 秒，速度指令归零稳态收敛 8 秒后结束定时流程并保持在 `super_29` 零速主动平衡站立（避免直接切回开环 `stand` 失稳）。再次触发前需要松开 RT。流程中或结束后可以按 **A** 切回 `stand`，或按 **START** 切到 `idle`。

在 `stand` 下按一次 **LT**（左扳机）可运行 `super_29` 的定时原地踏步流程：先零速等待 `lt_jog_conf.wait_seconds`（默认 5 秒），再以 `run_mode=1` 原地踏步 `lt_jog_conf.jog_seconds`（默认 5 秒），随后零速停稳 `lt_jog_conf.settle_seconds`（默认 8 秒）并保持在 `super_29` 零速主动平衡站立。该流程需要 469D 的 `6.5run` 模型；使用无 `run_mode` 输入的 `4651` 模型时会被忽略并打印告警。再次触发前需要松开 LT。

状态说明：

- idle：空闲状态，关节没有力矩输出

- keep：保持状态，关节保持当前位置

- zero：归零状态，关节回到零位

- stand：站立状态，关节回到站立位置

- walk_leg：行走状态，上半身保持不动。此时按住LB，推动左摇杆可以控制机器人行走，推动右摇杆可以控制机器人转弯

- walk_leg_arm：行走状态，肩部pitch跟随行走。此时按住LB，推动左摇杆可以控制机器人行走，推动右摇杆可以控制机器人转弯

**注：由于模型迭代更新，控制真机行走时请使用 walk_leg_arm 模式，仿真时二者皆可。**

