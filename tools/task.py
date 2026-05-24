# 管理自启动任务

import tempfile
# -*- coding: utf-8 -*-

try:
    import os
    import sys
    sys.path.append(os.path.dirname(__file__))
    from _common import *
except BaseException as e:
    raise e

TASK_DIR = os.path.abspath(os.path.join(ROOT_DIR, "tasks"))
assert os.path.isdir(TASK_DIR)


def service_name(service_file: str):
    name = os.path.basename(service_file)
    if not name.endswith(".service"):
        return ""
    name = name[:name.rindex(".")]
    return "ifr-auto-" + name


def get_service_status(service_name):

    try:
        subprocess.check_output(['systemctl', 'status', service_name], stderr=subprocess.STDOUT)
        installed = True
    except subprocess.CalledProcessError as e:
        installed = "Loaded" in e.output.decode().strip()
    try:
        subprocess.check_output(
            ['systemctl', 'is-enabled', service_name],
            stderr=subprocess.STDOUT)
        enabled = True
    except subprocess.CalledProcessError as e:
        # print(e.output.decode().strip())
        enabled = False
    try:
        subprocess.check_output(
            ['systemctl', 'is-active', service_name],
            stderr=subprocess.STDOUT)
        active = True
    except subprocess.CalledProcessError as e:
        # print(e.output.decode().strip())
        active = False

    return installed, enabled, active


def main():
    args = [s.strip() for s in " ".join(sys.argv[1:]).split(",") if s.strip()]
    

    INSTALL_DIR = "/etc/systemd/system"
    assert os.path.isdir(INSTALL_DIR)
    TASKS = [os.path.join(TASK_DIR, fn) for fn in sorted(os.listdir(TASK_DIR))]
    TASK_NAME = [x for x in [service_name(x) for x in TASKS] if x]
    TASK_NAME_MAP = {k: v for k, v in {service_name(v): v for v in TASKS}.items() if k}
    show_table([[name] + list(get_service_status(name)) for name in TASK_NAME], ["服务", "安装", "启用", "运行中"])

    funcs = ui_select_multi("选择工作:", ["install", "enable", "disable", "start", "stop"], ans = args.pop(0) if args else None)
    if len(funcs):
        for task in ui_select_multi("选择服务:", TASK_NAME, ans = args.pop(0) if args else None):
            for func in funcs:
                if "install" == func:
                    file = TASK_NAME_MAP[task]
                    with tempfile.NamedTemporaryFile("w+", delete=False, prefix="ifr-ros2-task-", suffix=".service") as tf, \
                            open(file, 'r') as f:
                        tf.write(f.read().replace("{{ROOT_DIR}}", ROOT_DIR).replace("{{SRV_NAME}}", task))
                        tmp_file = tf.name
                    install = os.path.join(INSTALL_DIR, task + ".service")
                    exec_cmd("sudo", "mv", tmp_file, install)
                else:
                    exec_cmd("sudo", "systemctl", func, task + ".service")

    # print(TASK_NAME)
    # print(service_name('ros2-rm-aim.service'))


if __name__ == "__main__":
    main()
    # print(get_service_status("ifr-auto-ros2-rm-aim"))
