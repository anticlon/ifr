# 初始化整个仓库
try:
    import os
    import sys
    sys.path.append(os.path.dirname(__file__))
    from _common import *
    import tempfile
except BaseException as e:
    raise e


def main():
    def check_sudo():
        exec_cmd("sudo", "echo", "success")

    def make_abs_conf():
        """在/etc配置工作目录"""
        conf_dir = os.path.expanduser("~/.ifr-ros2")
        conf_loc = os.path.join(conf_dir, "LOC")
        conf_source = os.path.join(conf_dir, "source.bash")
        source_bash = os.path.join(ROOT_DIR, "source.bash")
        global_source = os.path.expanduser("~/.bashrc")
        global_source_cmd = "source " + conf_source
        assert os.path.exists(source_bash) and os.path.isfile(source_bash)
        assert os.path.exists(global_source) and os.path.isfile(global_source)
        if os.path.exists(conf_dir) and \
                os.path.exists(conf_loc) and os.path.isfile(conf_loc):
            with open(conf_loc, 'r', encoding='utf8') as f:
                old_loc = f.read()
            if ROOT_DIR != old_loc:
                if not ui_select("检测到旧的配置[" + conf_loc + "]路径: " + old_loc + ", 是否替换为当前路径: " + ROOT_DIR, {
                    0: "NO, 退出",
                    1: "YES, 覆盖并继续",
                })[0]:
                    exit(-1)
            else:
                print("检测到已经配置路径", conf_loc, "->", ROOT_DIR, "与当前路径一致, 跳过")
                return

        def write_root_file(file: str, ctx):
            override = os.path.exists(file)
            if override:
                stat_info = os.stat(file)
            with tempfile.NamedTemporaryFile("w+", delete=False) as f:
                f.write(ctx)
                tmp_file = f.name
            exec_cmd("sudo", "mv", "-vf", tmp_file, file)
            if override:
                exec_cmd("sudo", "chown", f"{stat_info.st_uid}:{stat_info.st_gid}", file)
                exec_cmd("sudo", "chmod", f"{stat_info.st_mode & 0o777:o}", file)
            else:
                exec_cmd("sudo", "chmod", "a+r", file)

        exec_cmd("sudo", "mkdir", "-vp", conf_dir)
        write_root_file(conf_source, "source " + source_bash)
        print("成功写出配置文件:", conf_source)

        with open(global_source, 'r') as f:
            global_source_raw = f.read()
        if global_source_cmd in global_source_raw:
            print(global_source, "中已存在命令", global_source_cmd, "跳过写出")
        else:
            print(global_source, "中不存在命令", global_source_cmd, "准备写出")
            write_root_file(
                global_source,
                global_source_raw +
                "\n" +
                global_source_cmd +
                ' # yuanlu ifr ros2 auto source\n')
            print("成功向", global_source, "写出命令", global_source_cmd)
        write_root_file(conf_loc, ROOT_DIR)
        print("成功写出配置文件:", conf_loc)

    def change_gitmodules_origin():
        """更换gitmodules的源"""
        origins = [
            "https://github.com/",
            "git@github.com:",
            "https://github-proxy-ad.nioint.com/",
        ]
        _, origin = ui_select("请选择源:", {i + 1: v for i, v in enumerate(origins)},
                              allow_none=0)
        if origin is None:
            return

        for old in origins:
            unset_cmd = f'git config --local --unset url."{old}".insteadOf || true'
            exec_cmd(unset_cmd, shell=True)
            # exec_cmd(f"git submodule foreach --recursive '{unset_cmd}'", shell=True)
        for relpace in origins:
            if origin != relpace:
                set_cmd = f'git config --local --add url."{origin}".insteadOf "{relpace}"'
                exec_cmd(set_cmd, shell=True)
                # exec_cmd(f"git submodule foreach --recursive '{set_cmd}'", shell=True)
        print("成功更换源:", origin)

    def pull_submodule():
        """拉取git子模块"""
        modules = {
            "ros2 deploy工具": "deploy",
            "公用库": "ws-cv/src",
            "ZED库": "ws-zed/src/zed-ros2-wrapper",
            "rm自瞄": "ws-rm/src",
            "rm哨兵前置库": "ws-sentry-lib/src",
            "robocon": "ws-rc/src",
        }
        use_proxy = ui_select("是否使用proxychains拉取git:", {1: '是', 0: '否'}, 0)[0]
        result = ui_select_multi("请选择拉取的子模块:", modules.keys())
        for idx in result:
            module = modules[idx]
            cmd = ["git", "submodule", "update", "--init", "--recursive", module]
            if use_proxy:
                cmd = ["proxychains"] + cmd
            exec_cmd(*cmd)

    def apt_install():
        FILE = os.path.join(DATA_DIR, "aptpkgs.list")
        assert os.path.isfile(FILE), f"Not Found: {FILE}"
        if not ui_select("是否安装依赖:", {0: "跳过", 1: "安装"})[0]:
            return
        exec_cmd("sudo", "apt", "update")
        with open(FILE, 'r') as f:
            cmd = "sudo apt install -y".split(" ") + [s.strip() for s in f.readlines()]
            exec_cmd(" ".join(cmd), show="sudo apt install -y [...]", shell=True)

    funcs = {
        "检测sudo": check_sudo,
        "配置路径": make_abs_conf,
        "更换git源": change_gitmodules_origin,
        "拉取子模块": pull_submodule,
        "安装依赖": apt_install,
    }
    for name, func in funcs.items():
        print(">" * 20, "开始执行:", name, "<" * 20)
        func()


if __name__ == "__main__":
    main()
