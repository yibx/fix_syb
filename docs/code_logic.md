# SRC1212 项目逻辑与使用说明

## 1. 项目概览

该项目主要控制机械臂任务流程，结合视觉、RTK、CAN 总线和 TCP 通信实现远程指令接收、机械臂运动控制与状态反馈。

主要文件：
- `src/main.c`：程序入口，初始化日志、传感器线程、服务器线程，并启动主事件循环。
- `src/arm_state.c`：机械臂状态机核心，实现基于事件的状态转换与动作调度。
- `include/common.h`：共享数据结构、外部变量声明、事件类型定义。
- `makefile`：构建规则，编译 `src/` 下的 C 源码并输出可执行程序。

## 2. `src/main.c` 逻辑

### 2.1 初始化步骤

1. 生成日志文件名并打开两个日志文件：普通日志 `g_p_file` 与雷达日志 `g_p_radar_file`。
2. 绑定底部激光雷达：`bindBottomLidar("192.168.1.102", 2368)`。
3. 绑定侧面激光雷达：`bindLeftSideLidar("192.168.1.102", 2370)`。
4. 启动各自的检测线程：底部雷达线程和侧面雷达线程。
5. 启动 TCP 服务器线程：`server()` 函数负责接收远程客户端请求。

### 2.2 事件队列与状态机

- 初始化全局状态为 `arm_unknown_state`。
- 初始化事件信号量：
  - `event_producer` 初始值为 1
  - `event_customer` 初始值为 0
- 主循环不断调用 `get_event(&arm_event)` 从事件队列取出事件。
- 取出事件后调用 `handle_arm_event(&arm_event)` 进入 `arm_state.c` 的状态机处理。

### 2.3 运行特性

- `main.c` 中的主循环永远运行；`fclose` 代码块当前不可达。
- 该程序为事件驱动模型，主要依赖 `send_event` / `get_event` 在各线程间传递 `Arm_Event`。

## 3. `src/arm_state.c` 逻辑

### 3.1 全局状态与参数

`arm_state.c` 定义了机械臂状态机核心数据：
- `g_arm_state`：当前机械臂状态
- `g_arm2_AB_angle`、`g_alt_gap`、`g_distance_3d`：目标位置、角度、高度差等参数
- `g_flag`、`g_alt_flag`、`g_need_lock_flag` 等辅助标志，用于多轮位置和高度调整

### 3.2 主状态机函数

`handle_arm_event(struct Arm_Event *arm_event)`：

- 根据当前 `g_arm_state` 和事件类型 `arm_event->event_type` 选择处理分支。
- 依赖 `send_message` 向服务器线程发送反馈信息。
- 依赖 `move_arm12()`、`move_arm1()`、`move_arm2()`、`move_arm3()`、`move_arm4()` 等运动函数触发实际机械臂动作。

### 3.3 关键状态说明

- `arm_unknown_state`
  - 这是初始状态。
  - 收到 `request_received_event` 后：计算目标角度、目标距离、记录日志。
  - 检查 `check_incline1()`、`check_incline2()`、`check_arms()`，若任一失败则进入对应异常状态。
  - 否则进入 `arm_initial_state` 并调用 `move_arm12()`。

- `arm_initial_state`
  - 等待 `arm12_cmp_event`。
  - 事件到达后进入 `arm_above_ship_state` 并启动 `move_arm1()`。

- `arm_above_ship_state`
  - 等待 `arm1_cmp_event`。
  - 事件到达后进入 `arm1_ready_state` 并启动 `move_arm2()`。
  - 若收到 `arm_fail_event`，进入 `arm_encounter_issue`。

- `arm1_ready_state`
  - 等待 `arm2_cmp_event`。
  - 事件到达后进入 `arm2_ready_state` 并启动 `move_arm3()`。

- `arm2_ready_state`
  - 等待 `arm3_cmp_event`。
  - 事件到达后进入视觉位置调整阶段 `arm_wait_adjust`。

- `arm_wait_adjust`
  - 处理视觉定位结果 `position_event`。
  - 根据目标是否位于图像前方决定进入第一轮方向调整或继续等待。
  - 如连续丢失位置进入失败状态。

- 之后状态包括：
  - `arm_first_direction`
  - `arm_first_distance`
  - `arm_second_direction`
  - `arm_getting_alt`
  - `arm_adjust_alt`
  - `arm_third_direction`
  - `arm_get_close1`
  - `arm_get_close1_lr`
  - `arm_get_close2`
  - `arm_get_close3`
  - `arm_get_close4`
  - `arm_try_lock`

这些状态共同完成方向、远近、高度、靠近和锁定动作的连续调整。

- `arm4_ready_state`、`arm_start_back_state`、`arm_on_leave`、`arm4_back_state`、`arm3_back_state`、`arm2_back_state`、`arm_recovered`
  - 对接完成后按顺序收回机械臂，最终进入恢复状态。

- 异常状态 `arm_incline1_issue`、`arm_incline2_issue`、`arm_RTK_issue`、`arm_pose_issue`
  - 这些状态仅在收到 `reset_event` 后才返回 `arm_unknown_state`。

### 3.4 事件与服务器反馈

- `arm_state.c` 使用 `send_message()` 将 `Server_Message` 发送回服务器线程。
- 这些反馈类型包括：
  - `notify_start_move_arm12`
  - `notify_start_move_arm1`
  - `notify_start_move_arm2`
  - `notify_start_move_arm3`
  - `notify_adjusting`
  - `notify_wait_adjust`
  - `notify_first_direction`
  - `notify_first_distance`
  - `notify_second_direction`
  - `notify_getting_alt`
  - `notify_adjust_alt`
  - `notify_third_direction`
  - `notify_get_close1`
  - `notify_get_close2`
  - `notify_get_close3`
  - `notify_get_close4`
  - `notify_try_lock`
  - `notify_connect_cmp`
  - `notify_failue`

这些消息用于通知上位机当前机械臂任务阶段和状态。

## 4. `makefile` 说明

### 4.1 变量定义

- `CC = gcc`
- `CFLAGS = -Wall -Wextra -pthread -Iinclude`
- `LDFLAGS = -lm -lwiringPi`
- `SRCDIR = src`
- `INCDIR = include`
- `OBJDIR = build`
- `BINDIR = bin`
- `TARGET = mytool`

### 4.2 规则

- `all`: 生成 `bin/mytool`。
- `$(BINDIR)/$(TARGET)`: 链接所有 `build/*.o` 对象文件。
- `$(OBJDIR)/%.o`: 将每个 `src/*.c` 编译为 `build/*.o`。
- `tools`: 构建 `tools/` 目录下的单文件工具。
- `clean`: 删除构建输出目录和可执行文件。

### 4.3 注意事项

- 当前 `makefile` 依赖 `gcc`、GNU Make 和 `wiringPi`。
- Windows 环境下，当前检测到的 `make` 可能为 `mingw-get`，这不是正确的构建工具。
- 请在真实的 Linux 或 MSYS2/MinGW-w64 环境中使用 `make`，并确保已经安装 `gcc`。

## 5. 使用说明

### 构建主程序

```sh
make
```

### 构建工具程序

```sh
make tools
```

### 清理构建输出

```sh
make clean
```

## 6. 当前已完成的注释

- 已为 `src/main.c` 添加入口、初始化、线程启动和主事件循环注释。
- 已为 `src/arm_state.c` 添加状态机整体说明、全局参数说明和关键状态说明。
- 已为 `makefile` 添加顶部注释，说明构建用途和环境提示。

## 7. 进一步建议

- 如果要继续重构，建议将 `arm_state.c` 中每个大状态分支提取成独立函数。
- 可将 `Server_Message` 发送逻辑与动作执行逻辑分离，降低状态机复杂度。
