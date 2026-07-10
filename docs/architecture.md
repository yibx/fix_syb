# SRC1212 项目整体架构图

```mermaid
flowchart TD
    subgraph Process[主程序进程]
      Main[main.c<br/>主线程]
      ServerThread[server() 线程]
      LidarBottom[底部雷达线程]
      LidarSide[侧面雷达线程]
      ArmState[arm_state.c<br/>机械臂状态机]
      EventQueue[common.c<br/>Arm_Event 队列]
      MessageQueue[message.c<br/>Server_Message 队列]
    end

    subgraph Network[网络层]
      Client[远程客户端]
    end

    subgraph Sensor[传感器]
      BottomLidar[底部激光雷达]
      SideLidar[侧面激光雷达]
    end

    Client -->|TCP 请求| ServerThread
    ServerThread -->|parse Client_Message| Main
    ServerThread -->|send_event()| EventQueue
    EventQueue -->|get_event()| Main
    Main -->|handle_arm_event()| ArmState
    ArmState -->|send_message()| MessageQueue
    MessageQueue -->|get_message()| ServerThread
    ServerThread -->|TCP 响应| Client

    BottomLidar -->|数据采集| LidarBottom
    SideLidar -->|数据采集| LidarSide
    LidarBottom -->|障碍/距离检测| Main
    LidarSide -->|障碍/距离检测| Main

    Main -->|启动| ServerThread
    Main -->|启动| LidarBottom
    Main -->|启动| LidarSide
    Main -->|共享日志| g_p_file
    Main -->|共享雷达日志| g_p_radar_file
```

## 说明

- `main.c` 负责程序入口、日志初始化、线程启动以及主事件循环。
- `server.c` 负责 TCP 连接、客户端消息解析、响应生成和服务器状态机。
- `common.c` 实现 `Arm_Event` 事件队列，用于将客户端/视觉数据转发给主线程。
- `arm_state.c` 实现机械臂状态机，负责动作决策和阶段切换。
- `message.c` 实现 `Server_Message` 队列，用于将机械臂状态反馈回服务器线程。
- 雷达线程负责底部和侧面激光雷达数据采集，并将结果提供给主程序。
