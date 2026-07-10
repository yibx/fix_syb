# SRC1212 Project Refactor

## 目录结构

- `src/`: 主程序源文件
- `include/`: 公共头文件
- `tools/`: 辅助测试和工具程序
- `build/`: 编译输出对象文件目录
- `bin/`: 可执行文件输出目录
- `docs/`: 文档和说明文件
- `backup/`: 备份源文件

## 构建

使用 `make` 编译主程序：

    make

构建工具程序：

    make tools

清理输出：

    make clean

## 说明

- `src/main.c` 是主程序入口
- `src/server.c` 提供 TCP 服务
- `src/move.c` 与 `include/move.h` 管理机械臂运动控制
- `tools/` 下包含测试客户端和单一功能程序

如果需要进一步重构模块，请继续将 `src/` 内功能拆分为更小子模块。