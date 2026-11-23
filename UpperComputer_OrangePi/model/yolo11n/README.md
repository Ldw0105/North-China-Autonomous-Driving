# YOLO11n 赛事模型

启用 YOLO 的赛事模式从本目录加载归档的 `best.onnx`。类别顺序和张量规格见 [label_list.txt](label_list.txt) 与 [model_info.json](model_info.json)。在上位机目录中运行以下命令校验权重。

```bash
sha256sum model/yolo11n/best.onnx
```

比赛归档的 SHA-256 为 `ca164ccaad87c2ae78fee0089b349ffc6f5299075c2bb298774477614f031477`。输入为 RGB float32 `[1, 3, 640, 640]`，输出为 `[1, 18, 8400]`，由上位机解码 4 个框坐标和 14 个类别分数并执行 NMS。通用 COCO 权重的类别顺序与此模型不同。
