import os
import json
from typing import TypedDict
import yaml


class MatlabData(TypedDict):
    ImageSize: "tuple[int,int]"  # (height, width)
    K: "tuple[tuple[float,float,float],tuple[float,float,float],tuple[float,float,float]]"  # (3, 3)
    RadialDistortion: "tuple[float,float,float]"  # (k1, k2, k3)
    TangentialDistortion: "tuple[float,float]"  # (p1, p2)


ROOT_DIR = os.path.dirname(os.path.abspath(__file__))


def matlab2ros(matlab_file, ros_file):
    with open(matlab_file, "r") as f:
        matlab_data: "MatlabData" = json.load(f)
    ros_data = {
        "image_width": matlab_data["ImageSize"][1],
        "image_height": matlab_data["ImageSize"][0],
        "camera_name": "dxi_camera",
        "camera_matrix": {
            "rows": 3,
            "cols": 3,
            "data": [v for row in matlab_data["K"] for v in row],
        },
        "distortion_model": "plumb_bob",
        "distortion_coefficients": {
            "rows": 1,
            "cols": 5,
            "data": [
                matlab_data["RadialDistortion"][0],
                matlab_data["RadialDistortion"][1],
                matlab_data["TangentialDistortion"][0],
                matlab_data["TangentialDistortion"][1],
                matlab_data["RadialDistortion"][2],
            ],
        },
        "rectification_matrix": {
            "rows": 3,
            "cols": 3,
            "data": [1.0 if i == j else 0.0 for i in range(3) for j in range(3)],
        },
        "projection_matrix": {
            "rows": 3,
            "cols": 4,
            "data": [v for row in matlab_data["K"] for v in list(row) + [0.0]],
        },
    }
    with open(ros_file, "w") as f:
        yaml.dump(
            ros_data,
            f,
            default_flow_style=None,
            sort_keys=False,
            allow_unicode=True,
            encoding="utf-8",
        )
    print(f"Converted {matlab_file} to {ros_file}")


if __name__ == "__main__":
    # 将matlab的相机参数文件转换为ros的yaml格式文件
    # 先将matlab导出的json文件内容放在当前脚本同一目录下的matlab.json中
    # 然后运行脚本，将生成ros.yaml文件

    # matlab脚本:
    # json_str=jsonencode(cameraParams);
    # fid = fopen('matlab.json', 'w');
    # fprintf(fid, '%s', json_str);
    # fclose(fid);
    matlab_file = os.path.join(ROOT_DIR, "matlab.json")
    ros_file = os.path.join(ROOT_DIR, "ros.yaml")
    matlab2ros(matlab_file, ros_file)
