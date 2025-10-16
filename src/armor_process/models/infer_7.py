# predict_9_bn_dropout.py
# 只有一半的情况能识别3,会跳到1和6
import torch
import torch.nn as nn
from PIL import Image
import cv2
import numpy as np
import sys

# -----------------------------
# 模型定义（与训练结构保持一致）
# -----------------------------
class DigitCNN(nn.Module):
    def __init__(self):
        super(DigitCNN, self).__init__()
        # 卷积层 + BatchNorm2d + ReLU + MaxPool
        self.conv_layer = nn.Sequential(
            nn.Conv2d(1, 16, 3, padding=1),
            nn.BatchNorm2d(16),
            nn.ReLU(),
            nn.MaxPool2d(2),
            
            nn.Conv2d(16, 32, 3, padding=1),
            nn.BatchNorm2d(32),
            nn.ReLU(),
            nn.MaxPool2d(2)
        )
        # 全连接层 + Dropout
        self.fc_layer = nn.Sequential(
            nn.Flatten(),
            nn.Linear(32*7*5, 128),
            nn.ReLU(),
            nn.Dropout(p=0.5),
            nn.Linear(128, 9)
        )

    def forward(self, x):
        x = self.conv_layer(x)
        x = self.fc_layer(x)
        return x

# -----------------------------
# 全局模型缓存
# -----------------------------
_digit_model = None
_digit_model_path = None

# -----------------------------
# 加载模型
# -----------------------------
def load_digit_model(model_path, device="cpu"):
    model = DigitCNN().to(device)
    state_dict = torch.load(model_path, map_location=device)
    model.load_state_dict(state_dict, strict=True)
    model.eval()
    return model

# -----------------------------
# 图像预处理
# -----------------------------
def preprocess_image(img):
    if img is None:
        print("输入图像为空")
        return None
    if len(img.shape) == 2:
        img_pil = Image.fromarray(img).convert('L')
    else:
        img_pil = Image.fromarray(cv2.cvtColor(img, cv2.COLOR_BGR2RGB)).convert('L')
    
    img_pil = img_pil.resize((20, 28), Image.Resampling.LANCZOS if hasattr(Image, 'Resampling') else Image.LANCZOS)
    img_array = np.array(img_pil, dtype=np.float32) / 255.0
    # 保持训练归一化一致
    img_array = (img_array - 0.5) / 0.5
    img_array = img_array[np.newaxis, np.newaxis, :, :]
    img_tensor = torch.from_numpy(img_array).float()
    return img_tensor

# -----------------------------
# 推理函数
# -----------------------------
def predict_number(image_path, model_path, verbose=True):
    global _digit_model, _digit_model_path
    try:
        device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
        
        # 读取图像
        img = cv2.imread(image_path, cv2.IMREAD_GRAYSCALE)
        if img is None:
            print(f"无法读取图像 {image_path}")
            return -1
        
        # 预处理
        input_tensor = preprocess_image(img)
        if input_tensor is None:
            return -1
        input_tensor = input_tensor.to(device)

        # 加载模型（全局缓存）
        if _digit_model is None or _digit_model_path != model_path:
            _digit_model = load_digit_model(model_path=model_path, device=device)
            _digit_model_path = model_path

        # 推理
        with torch.no_grad():
            output = _digit_model(input_tensor)
            probs = torch.softmax(output, dim=1)
            pred_class = torch.argmax(probs, dim=1).item()

        if verbose:
            prob_list = probs.cpu().numpy()[0]
            for i, p in enumerate(prob_list):
                print(f"数字 {i+1} 的概率: {p:.4f}")

        digit_map = {i: i+1 for i in range(9)}
        return digit_map.get(pred_class, -1)

    except Exception as e:
        print(f"predict_number 推理错误: {e}")
        return -1

# -----------------------------
# 命令行测试
# -----------------------------
if __name__ == "__main__":
    if len(sys.argv) != 3:
        print("用法: python predict_9_bn_dropout.py <图片路径> <模型路径>")
        exit(1)
    
    img_path = sys.argv[1]
    model_path = sys.argv[2]
    result = predict_number(img_path, model_path)
    print(f"预测结果: {result}")
