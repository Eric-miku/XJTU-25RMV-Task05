# predict_28x20.py
import torch
import torch.nn as nn
from PIL import Image
import cv2
import numpy as np
import sys
import os

# -----------------------------
# CNN 模型定义（与训练时保持一致）
# -----------------------------
class SmallImageCNN(nn.Module):
    def __init__(self, num_classes=9):
        super(SmallImageCNN, self).__init__()
        self.features = nn.Sequential(
            nn.Conv2d(3, 32, kernel_size=3, padding=1),
            nn.BatchNorm2d(32),
            nn.ReLU(inplace=True),
            nn.Conv2d(32, 32, kernel_size=3, padding=1),
            nn.BatchNorm2d(32),
            nn.ReLU(inplace=True),
            nn.MaxPool2d(2),

            nn.Conv2d(32, 64, kernel_size=3, padding=1),
            nn.BatchNorm2d(64),
            nn.ReLU(inplace=True),
            nn.Conv2d(64, 64, kernel_size=3, padding=1),
            nn.BatchNorm2d(64),
            nn.ReLU(inplace=True),
            nn.MaxPool2d(2),

            nn.Conv2d(64, 128, kernel_size=3, padding=1),
            nn.BatchNorm2d(128),
            nn.ReLU(inplace=True),
            nn.AdaptiveAvgPool2d((3, 2))
        )
        self.classifier = nn.Sequential(
            nn.Dropout(0.5),
            nn.Linear(128*3*2, 256),
            nn.ReLU(inplace=True),
            nn.Dropout(0.5),
            nn.Linear(256, num_classes)
        )

    def forward(self, x):
        x = self.features(x)
        x = x.view(x.size(0), -1)
        x = self.classifier(x)
        return x

# -----------------------------
# 全局模型缓存
# -----------------------------
_model = None
_model_path = None
_class_names = None
_device = torch.device("cuda" if torch.cuda.is_available() else "cpu")

# -----------------------------
# 加载模型
# -----------------------------
def load_model(model_path):
    global _model, _class_names
    if not os.path.exists(model_path):
        raise FileNotFoundError(f"模型文件不存在: {model_path}")
    
    checkpoint = torch.load(model_path, map_location=_device)
    class_names = checkpoint.get('class_names', [str(i) for i in range(9)])
    model_name = checkpoint.get('model_name', 'small_cnn')
    num_classes = len(class_names)
    
    # 创建模型
    model = SmallImageCNN(num_classes=num_classes).to(_device)
    model.load_state_dict(checkpoint['model_state_dict'])
    model.eval()
    
    _model = model
    _class_names = class_names

# -----------------------------
# 图像预处理
# -----------------------------
def preprocess_image(image_path):
    if not os.path.exists(image_path):
        print(f"图片文件不存在: {image_path}")
        return None
    
    # 用 cv2 读取彩色图片
    img = cv2.imread(image_path)
    if img is None:
        print(f"无法读取图片: {image_path}")
        return None
    
    # Resize 到训练时的 28x20
    img = cv2.resize(img, (20, 28))
    img = img.astype(np.float32) / 255.0
    # 归一化 (0.5, 0.5)
    img = (img - 0.5) / 0.5
    # HWC -> CHW
    img = np.transpose(img, (2, 0, 1))
    img = np.expand_dims(img, 0)  # (1, C, H, W)
    tensor = torch.from_numpy(img).float()
    return tensor.to(_device)

# -----------------------------
# 推理函数
# -----------------------------
def predict_number_2(image_path, model_path):
    global _model, _model_path, _class_names
    
    if _model is None or _model_path != model_path:
        load_model(model_path)
        _model_path = model_path
    
    input_tensor = preprocess_image(image_path)
    if input_tensor is None:
        return None
    
    with torch.no_grad():
        output = _model(input_tensor)
        pred_idx = torch.argmax(output, dim=1).item()
        pred_label = _class_names[pred_idx]
    
    return pred_label

# -----------------------------
# 命令行测试
# -----------------------------
if __name__ == "__main__":
    if len(sys.argv) != 3:
        print("用法: python predict_28x20.py <图片路径> <模型路径>")
        exit(1)
    
    img_path = sys.argv[1]
    model_path = sys.argv[2]
    
    result = predict(img_path, model_path)
    print(f"预测结果: {result}")
