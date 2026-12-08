# Franka 控制面板

一个常驻的网页面板，用来启动、停止和查看机器人这一整套进程：机器人控制（franka_control）+ MoveIt、API 服务器、RViz。面板本身不随服务器一起重启，所以服务器卡死时也能在面板里处理。

## 启动

```bash
cd ~/Documents/FrankaServer
sudo tools/panel/start_panel.sh
```

然后在浏览器打开 `http://<这台电脑的 IP>:5050`，手机、平板都可以。

- 需要 `sudo`：机器人控制必须以 root 运行，面板要能启动和停止它。
- 面板在这个终端里运行，按 Ctrl-C 只会停掉面板本身，**不会**停掉机器人和服务器。
- 不加 sudo 也能启动（例如只看状态、或者在仿真模式下测试），但真机的 root 进程无法启停，页面顶部会有红色提示。

## 能做什么

| 功能 | 说明 |
|---|---|
| 全部启动 | 先启动机器人控制 + MoveIt，等 MoveIt 打印 “You can start planning now” 后，再启动 API 服务器 |
| 全部停止 | 顺序相反：RViz → API 服务器 → 机器人控制 |
| 单独启动/停止/重启 | 每个进程一组按钮 |
| 模式切换 | 真机（`franka_control.launch robot_ip:=192.168.1.100`）或仿真（`demo.launch`），只能在机器人控制停止时切换 |
| 端口 | 显示 11311（ROS master）和 5000（API 服务器）被谁占着（PID、用户、命令），占用者是不是面板启动的；可以一键释放 |
| 机器人 | STOP（停止运动）、错误恢复、夹爪回零，并能打开控制页 `/ui` 和接口说明 `/help` |
| 关节 | 7 个关节的角度和离限位的余量，余量小于 0.2 rad 变黄、小于 0.05 rad 变红；夹爪开口 |
| 相机 | D435 实时画面（API 服务器的 `/camera/stream`） |
| 控制页 | 现有的 `/ui` 可以直接嵌在面板里用 |
| RViz | 在这台电脑的屏幕上打开 RViz，以你的用户身份运行，不是 root |
| 日志 | 每个进程的实时日志，也可以看上一次运行的日志；文件在 `tools/panel/logs/` |

## 为什么停得干净

- 面板把每个进程放在**单独的进程组**里启动，停止时向整组发信号：先 SIGINT，15 秒内没退出就发 SIGTERM，再过 5 秒发 SIGKILL。最后确认端口确实空了。
- 启动子进程时，会把 SIGINT 和 SIGTERM **恢复成默认处理**。从后台任务或脚本启动的进程，会继承“忽略 SIGINT”这一设置，这时 Ctrl-C 对它无效，这是“服务器关不掉”的一个常见原因。
- 端口被占时，面板不会再启动第二个实例（它也绑不上端口），而是提示是哪个 PID 占着。“释放端口”会结束占用者所在的整个进程组。
- 用终端启动的进程，面板也认得出来（显示为“非面板启动”），一样可以停止、释放端口。

## 设置（可选，写在 sudo 后面）

```bash
sudo FRANKA_PANEL_MODE=sim tools/panel/start_panel.sh
```

| 变量 | 默认值 | 含义 |
|---|---|---|
| `FRANKA_PANEL_HOST` / `FRANKA_PANEL_PORT` | `0.0.0.0` / `5050` | 面板监听地址 |
| `FRANKA_PANEL_MODE` | `real` | 启动时的模式：`real` 或 `sim` |
| `FRANKA_ROBOT_IP` | `192.168.1.100` | 真机 IP |
| `FRANKA_PANEL_MASTER_PORT` | `11311` | ROS master 端口 |
| `FRANKA_RESTFUL_HOST` / `FRANKA_RESTFUL_PORT` | `172.26.0.212` / `5000` | API 服务器，会原样传给服务器 |
| `FRANKA_PANEL_DISPLAY` | `:0` | RViz 显示在哪个屏幕 |

其他以 `FRANKA_` 开头的服务器设置（如 `FRANKA_STATE_DIR`）也会传给服务器。

## 注意

- 面板和 `/ui` 一样**没有登录**，能访问这个地址的人都能启停机器人，只在可信的局域网里用。
- 停止机器人控制会断开和机器人的连接；正在运动时请先按 STOP。
