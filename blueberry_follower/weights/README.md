# Model Weights

Place the trained YOLOv8 model here as:

```text
best.pt
```

Recommended source:

```text
/root/autodl-tmp/blueberry_train/runs/blueberry_yolov8s_1280_cloud_noamp/weights/best.pt
```

If you store the model somewhere else on the robot, pass it at launch:

```bash
ros2 launch blueberry_follower blueberry_follower.launch.py model_path:=/absolute/path/to/best.pt
```
