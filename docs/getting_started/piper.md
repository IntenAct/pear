# 在 AIO 使用 PEAR

在 `piper-aio-intenact` 目录运行 `./start console`，进入 **Models → PEAR → Setup**。AIO 调用相邻 pear 目录的 `./start-piper` 启动任务服务。相机、标定、机械臂和停止操作均由 AIO 管理。

## 首次安装

在 pear 根目录执行 `WORK_DIR="$PWD/.station" bash scripts/install.sh station`。已有环境缺少 MessagePack 时，执行 `uv pip install --python .station/envs/station/bin/python msgpack`。任务服务默认读取 `piper_station.yaml`，缺省时使用[模型配置示例](../../pear/deploy/station/control/robots/piper/station.example.yaml)。工位几何和关节设置由 AIO 随任务发送。

- **Remote API** 输入 OpenAI 兼容的 `/v1` 地址和模型名，点击 **Connect model**。仅在地址匹配时使用原配置的密钥文件。需要完整非流式回复的服务可在客户端配置中设置 `stream: false`。
- **Local** 需要[原版 Qwen 部署环境](../../examples/models/qwen3_8_27b_pear/deploy/README.md)、主模型、DFlash 权重和匹配的 GPU。按 AIO 的 `config/piper.models.example.json` 配置模型后选择 **Start model**。

## 执行与反馈

选择策略并输入指令，可上传最多 4 张参考图。步数为 0 表示不限步数。核实相机、关节零偏和现场状态后，在 **Devices** 确认使能，再按 **Start task → Confirm start**。

PEAR 保留原有对话、动作解析、双臂运动检查和任务记录。按 **Pause after step** 可在当前步骤结束后暂停。遇到不可达动作会自动重试最多 5 次。重试耗尽且机械臂已稳定时，服务会保留会话并暂停。核实现场后按 **Resume → Confirm resume**，PEAR 会重新观测并把实测反馈交给原会话。按 **Stop task** 请求停止。

独立部署任务服务时，在 AIO 的 **Task server** 中连接 `ws://127.0.0.1:19001/piper`。`/health` 返回模型、协议版本和忙闲状态。仅向可信主机开放。
