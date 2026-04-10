import torch
from ultralytics import YOLO

if __name__ == '__main__':
    # Confirm GPU
    print(f"Using GPU: {torch.cuda.get_device_name(0)}" if torch.cuda.is_available() else "WARNING: No GPU found")

    # Load YOLOv8 nano detection model
    model = YOLO("yolov8n.pt")

    # Train
    results = model.train(
        data=r"Mytest.v2i.yolov8\data.yaml",
        epochs=50,
        imgsz=640,
        batch=16,
        name="fire_detector_detect_v1",
        device=0,
        patience=10,
        val=True,
        exist_ok=True,
    )

    print("\n Detection model training complete!")
    print("Best model saved t   o: runs/detect/fire_detector_detect_v1/weights/best.pt")