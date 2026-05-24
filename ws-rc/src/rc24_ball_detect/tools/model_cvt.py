from ultralytics import YOLO
# import onnx
import os
import sys
import torch
import onnx
# print(torch, onnx)
# MODEL_DIR = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "model")
# assert os.path.isdir(MODEL_DIR), MODEL_DIR


def pt_to_onnx(dir: "str", imgsz=[480, 640], need=".pt"):
    for root, _, files in os.walk(dir):
        for file in files:
            if not file.endswith(need):
                continue
            abs_path = os.path.join(root, file)
            print(abs_path)
            model = YOLO(abs_path)
            model.export(format='onnx', imgsz=imgsz, opset=12)

            # Load a model
# model = YOLO('yolov8n.pt')  # load an official model
# # Export the model
# model.export(format='onnx', imgsz=[480, 640], opset=12)
# pt_to_onnx(MODEL_DIR)


def pt_to_torchscript(dir: "str", imgsz=[480, 640], need=".pt"):
    device = torch.device('cuda' ) #if torch.cuda.is_available() else 'cpu')
    print(device)
    print(torch.cuda.is_available())
    for root, _, files in os.walk(dir):
        for file in files:
            if not file.endswith(need):
                continue
            model_path = os.path.join(root, file)
            print(model_path)
            model = YOLO(model_path)
            model.model.to(device)
            
            # Export the model to TorchScript
            model.export(format="torchscript", device=device)


def test():
    import torch

    model_path = '/home/ifr/ifr-ros2/ws-rc24/src/rc24_ball_detect/model/ballv10.torchscript'  # 替换为实际的模型路径
    device = torch.device('cuda' if torch.cuda.is_available() else 'cpu')
    print(f"Using device: {device}")

    try:
        model = torch.jit.load(model_path)
        model.to(device)
        print("Model loaded successfully.")
        
        # 创建一个随机输入张量
        dummy_input = torch.rand(1, 3, 640, 640).to(device)  # 根据你的模型输入尺寸调整
        output = model(dummy_input)
        print("Model inference successful.")
        print(f"Output shape: {output.shape}")
    
    except torch.jit.Error as e:
        print(f"Error loading the model: {e}")
    except Exception as e:
        print(f"Error during inference: {e}")


MODEL_DIR = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "model")
print(MODEL_DIR)
# print(torch.cuda.is_available())
pt_to_torchscript(MODEL_DIR)
# test()