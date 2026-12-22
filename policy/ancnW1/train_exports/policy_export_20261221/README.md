# ACR8W Policy Export 2026-12-21

本目录只导出 ACR8W 当前训练/仿真使用的 policy，包括：

- 训练侧 rsl_rl checkpoint
- 训练快照配置 `params/env.yaml`、`params/agent.yaml`
- 部署侧 `rl_sar` YAML 配置
- 部署用 TorchScript `policy.pt`
- 部署用 ONNX `policy.onnx`

## 目录结构

```text
acr8w/
  deploy/
    base.yaml
    config.yaml
    policy.pt
    policy.onnx
  train/
    model_57800.pt
    params/
      env.yaml
      agent.yaml
README.md
SHA256SUMS.txt
```

## ACR8W

来源训练 run：

```text
logs/rsl_rl/ancn_acr8w_rough/2026-12-15_17-54-29_acr8w_mass124_extend
```

选择 checkpoint：

```text
model_57800.pt
```

部署配置：

```text
acr8w/deploy/base.yaml
acr8w/deploy/config.yaml
```

部署模型：

```text
acr8w/deploy/policy.pt
acr8w/deploy/policy.onnx
```

当前 `acr8w/deploy/config.yaml`：

```yaml
model_name: "policy.pt"
commands_scale: [1.5, 1.0, 1.0]
num_observations: 57
```

说明：

- `commands_scale: [1.5, 1.0, 1.0]` 是当前 kbd2js/joystick 映射方案。
- 满轴 joystick 输出 `ly=1.0`，经过该缩放后策略收到 `vx=1.5 m/s`。
- 如果下游直接给物理速度命令 `vx/vy/yaw`，应把 `commands_scale` 改回 `[1.0, 1.0, 1.0]`，以严格对齐训练快照。
- 训练快照中的观测 scale 是 `1.0`，训练命令范围是 `vx ±1.5`、`vy ±0.8`、`yaw ±1.0`。

## 一致性校验

导出时已做以下检查：

```text
ACR8W TorchScript vs ONNX 最大输出差异 ≈ 1.45e-4
ACR8W 部署 JIT vs 训练侧导出 JIT 最大输出差异 = 0
```

所有文件的 SHA256 见：

```text
SHA256SUMS.txt
```

## 使用建议

Isaac Lab 回放训练 checkpoint：

```text
acr8w/train/model_57800.pt
```

rl_sar sim2sim 部署：

```text
使用 acr8w/deploy/ 下的 YAML + TorchScript/ONNX 模型
```

注意：

- `acr8w/train/model_57800.pt` 是 rsl_rl 训练 checkpoint，不能直接作为 rl_sar 的 `policy.pt` 使用。
- `acr8w/deploy/policy.pt` 是 TorchScript 部署模型。
- `acr8w/deploy/policy.onnx` 是 ONNX 部署模型。
- 策略是 57 维 blind 观测，没有 height_scan。
