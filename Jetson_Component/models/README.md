# YOLO models

Put the game-piece model here and point **Game pieces → Model** at it
(default `models/gamepiece.engine`).

1. Collect images: with the Jetson running, use **Capture training image** in
   Vision-ui. Images land in `Jetson_Component/dataset/images/`. Get a few
   hundred across lighting, distances and partly hidden pieces.
2. Label them (Roboflow, CVAT, Label Studio) in YOLO format.
3. Train a **nano** model on a PC with a GPU (VRAM on the Orin Nano is shared
   with the ZED depth model):
   `yolo detect train model=yolo11n.pt data=data.yaml imgsz=640 epochs=150`
4. Copy `best.pt` to the Jetson and export **on the Jetson** (TensorRT engines
   only run on the GPU/TensorRT version they were built on):
   `yolo export model=best.pt format=engine half=True imgsz=640`
5. Set the model to `models/best.engine`, then Save & Apply.

Model files are not committed (see .gitignore). Keep `best.pt` somewhere safe.
