# SRC1212 服务器与事件模块文档

## 1. 概览

该文档描述 `src/server.c`、`src/message.c`、`src/common.c` 及 `include/server.h` 的逻辑。

核心职责：
- `server.c`：TCP 服务器、客户端请求解析、服务器状态机、消息转发和状态同步。
- `message.c`：Server_Message 队列实现，负责 Arm 状态机到服务器线程的通知。
- `common.c`：Arm_Event 队列实现，负责服务器到主线程/状态机的事件传递。
- `include/server.h`：客户端消息结构、响应类型和服务器接口定义。

## 2. `include/server.h`

### 2.1 定义内容

- `enum Client_Message_Type`
  - `move_request`
  - `request_state`
  - `recover_request`
  - `pause_request`
  - `adjust_request`
  - `position_response`
  - `coor_response`
  - `position_lost`
  - `coor_lost`
  - `reset_request`
  - `gps_request`

- `enum Arm_Message_Type`
  - `move_cmp`
  - `recover_cmp`

- `struct Client_Message`
  - `type`：消息类型
  - `x_coor`, `y_coor`, `z_coor`：目标坐标
  - `x_pos`, `y_pos`, `width`, `height`：图像目标位置属性
  - `gps_ip`, `gps_port`：GPS 连接参数

- `void* server();`
- `int handle_client_message(struct Client_Message message,int *p_resp);`

## 3. `src/common.c`

### 3.1 事件队列功能

- `event_producer` / `event_customer`：生产者/消费者信号量
- `g_arm_event`：全局事件缓存

### 3.2 接口

- `get_event(struct Arm_Event *p_arm_event)`
  - 消费端等待 `event_customer`
  - 读取全局事件数据到 `p_arm_event`
  - 释放 `event_producer`

- `send_event(struct Arm_Event arm_event)`
  - 生产端等待 `event_producer`
  - 写入全局事件数据
  - 释放 `event_customer`

## 4. `src/message.c`

### 4.1 服务端消息队列功能

- `message_producer` / `message_customer`：生产者/消费者信号量
- `g_server_message`：全局 Server_Message 缓存

### 4.2 接口

- `get_message(struct Server_Message *p_server_message)`
  - 消费端等待 `message_customer`
  - 读取全局消息数据
  - 释放 `message_producer`

- `send_message(struct Server_Message server_message)`
  - 生产端等待 `message_producer`
  - 写入全局消息数据
  - 释放 `message_customer`

## 5. `src/server.c`

### 5.1 文件顶部说明

该文件实现 TCP 服务器线程、客户端请求到状态机事件的转换、以及来自机械臂状态机的结果反馈处理。

### 5.2 核心定义

- `PORT 8888`
- `volatile bool g_pause_flag`
- `enum Server_State`
  - 定义了服务器的整个生命周期状态
- `enum Response_To_Client`
  - 定义了服务器返回给客户端的状态码
- `g_server_state`
  - 当前服务器状态
- `message_producer`, `message_customer`
  - 用于保护 `g_server_message`

### 5.3 主要函数

#### 5.3.1 `handle_client_message`

该函数根据当前 `g_server_state` 处理客户端请求：
- 在初始状态接收 `move_request`，生成 `request_received_event`，并进入 `server_request_sendout_state`。
- 在 `request_state` 查询状态时返回当前阶段响应。
- 在异常状态如 `server_pose_issue_state` / `server_incline1_issue_state` / `server_incline2_issue_state`
  - 支持 `reset_request` 复位到 `server_initial_state`
- 对不同阶段的视觉数据和坐标数据，转换成 `position_event` / `coor_event` / `position_lost_event` 等 Arm_Event
  - 并将 `server_state` 迁移到 `server_adjusting`

#### 5.3.2 `handle_arm_message`

该函数读取由 `arm_state.c` 发送的 `Server_Message`，完成服务器内部状态的转移：
- `notify_connect_cmp` -> `server_connected_state`
- `notify_start_move_arm1/2/3` -> 对应 `server_start_arm1/arm2/arm3`
- `notify_wait_adjust` / `notify_first_direction` / `notify_first_distance` / ...
  -> 进入对应的视觉调整状态
- `notify_leave` -> `server_leave`
- `notify_leave_complete` -> `server_recover`
- `notify_back_cmp` -> `server_initial_state` 或 `server_recover_complete`

该函数支持不同阶段的状态切换，保证客户端查询返回的阶段与机械臂真实进度保持一致。

#### 5.3.3 `server`

主线程逻辑：
- 初始化消息信号量
- 创建 TCP socket 并监听 `PORT`
- 接受客户端连接
- 在循环中读取客户端数据：
  - `type` 字符串解析成消息类型
  - 解析 `move_request`、`coor_response`、`position_response`、`gps_request`
  - 处理 `pause_request` 和特殊坐标 `0,0,0`
  - 调用 `handle_client_message` 生成响应码
- 发送 `respN` 回客户端
- 每次循环也调用 `handle_arm_message()`，用于处理来自机械臂状态机的反馈

### 5.4 数据解析格式

客户端消息协议格式：
- 前缀 `type`
- 根据类型附带不同数值字段
- 处理规则包括：
  - `move_request`: 解析 x,y,z 坐标
  - `coor_response`: 解析 x,y,z 坐标
  - `position_response`: 解析 x_pos,y_pos,width,height
  - `gps_request`: 解析 gps_ip 和 gps_port

### 5.5 注意点

- `server()` 使用 `setsockopt` 设置接收超时
- 如果 `recv` 返回 `0`，认为客户端断开并重新 accept
- 解析字符串使用 `atoi`、`strtod`、`strtol`，应注意输入格式与异常处理

## 6. 补充说明

### 6.1 生产者/消费者模式

- `common.c` 与 `message.c` 分别实现了两套信号量队列：
  - `send_event/get_event`：事件队列，主线程为消费者
  - `send_message/get_message`：服务器消息队列，server 线程为消费者

### 6.2 模块关系

- `server.c` 接收客户端请求并转化为 `Arm_Event`
- `common.c` 将 `Arm_Event` 传递到主线程的状态机
- `arm_state.c` 处理事件并执行动作，生成 `Server_Message`
- `message.c` 将 `Server_Message` 传递回 `server.c`
- `server.c` 根据 `Server_Message` 更新自身状态，保证客户端查询一致性

## 7. 建议改进方向

- 可以将 `server.c` 中大量状态分支提取为函数，简化 `handle_client_message` 和 `handle_arm_message`
- 建议把字符串解析逻辑封装成独立函数，避免 `buf+...` 解析错误
- `server.c` 可增加更严格的协议校验和错误返回
