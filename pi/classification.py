import torch
from ultralytics import YOLO
import os

if __name__ == '__main__':
    # Confirm GPU is available
    print(f"Using GPU: {torch.cuda.get_device_name(0)}" if torch.cuda.is_available() else "Warning: No GPU found")

    # Dataset paths
    TRAIN_DATA = r"archive (1)\Forest Fire Dataset\Training"

    # Load pretrained YOLOv8 nano classification model
    model = YOLO("yolov8n-cls.pt")

    # Train the model
    results = model.train(
        data=TRAIN_DATA,
        epochs=30,
        imgsz=224,
        batch=32,
        name="fire_detector_v1",
        device=0,
        patience=0,
        val=True,
        exist_ok=True,
    )

    print("\n Training complete!")
    print(f"Best model saved to: runs/classify/fire_detector_v1")