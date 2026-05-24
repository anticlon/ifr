import subprocess


def get_user():
    try:
        return subprocess.check_output(['git', 'config', 'user.name']).strip().decode('utf-8')
    except subprocess.CalledProcessError:
        return None


def get_email():
    try:
        return subprocess.check_output(['git', 'config', 'user.email']).strip().decode('utf-8')
    except subprocess.CalledProcessError:
        return None


if __name__ == "__main__":
    def __test__():
        # 调用函数获取用户姓名和邮箱
        git_username, git_email = get_user(), get_email()

        if git_username and git_email:
            print("Git 用户名:", git_username)
            print("Git 邮箱:", git_email)
        else:
            print("无法获取 Git 用户名和邮箱，请确保您已经安装并配置了 Git。")
    __test__()
