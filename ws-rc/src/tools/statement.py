from datetime import datetime
import os
import sys
try:
    sys.path.insert(0, os.path.dirname(__file__))
    import git_info
except Exception as e:
    raise e


def get_formatted_time():
    # 获取当前时间
    current_time = datetime.now()
    # 格式化时间为指定格式
    formatted_time = current_time.strftime("%Y/%m/%d %H:%M:%S")
    return formatted_time


STATIC_INFO = "\n".join([
    "/// 版权所有: 北方工业大学 IFR 实验室 DreamTeam 战队感知组",
    "/// Copyright: North China University of Technology IFR Laboratory DreamTeam Perception Group",
    "/// 网站(Website): https://github.com/ifr-cv",
    ""
])
DYNAMIC_INFO = "\n".join([
    "/// 创建者(Creator): {{author}} <{{email}}>",
    "",
])
DYNAMIC_MAP = {
    "author": lambda: git_info.get_user(),
    "email": lambda: git_info.get_email(),
    "time": lambda: get_formatted_time(),
}
ROOT_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def get_info():
    info = DYNAMIC_INFO
    for k, v in DYNAMIC_MAP.items():
        info = info.replace("{{"+k+"}}", v())
    return STATIC_INFO+info


def update_file(file: str):
    with open(file, 'r') as f:
        data = f.read()
    if data.startswith(STATIC_INFO):
        return True
    data = get_info()+data
    with open(file, 'w+') as f:
        f.write(data)


if __name__ == "__main__":
    print(get_info())
