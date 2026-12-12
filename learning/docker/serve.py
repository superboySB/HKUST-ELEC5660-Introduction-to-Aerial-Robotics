"""用同一容器同时提供 JupyterLab 和 3 个原课 NiceGUI 项目。"""

from pathlib import Path
import os
import runpy
import secrets
import signal
import subprocess
import sys
import time
import urllib.request

ROOT = Path(__file__).resolve().parents[2]
TOKEN = Path.home() / ".elec5660-token"
PORTS = (8888, 8081, 8082, 8083)


def app(phase):
    """三个模块都叫 sim，故使用独立进程，原作业的 app.py 无需改动。"""
    path = ROOT / "assignments" / f"proj1phase{phase}"
    os.chdir(path)
    sys.path.insert(0, str(path))
    from nicegui import ui

    original = ui.run

    def run(**kwargs):
        # 只改监听地址、端口和浏览器启动方式，保持每一阶段的仿真逻辑。
        kwargs.update(
            port=8080 + phase,
            host=os.environ.get("ELEC_BIND", "0.0.0.0"),
            show=False,
            reload=False,
            show_welcome_message=False,
        )
        original(**kwargs)

    ui.run = run
    runpy.run_path(str(path / "app.py"), run_name="__main__")


def ready():
    """检查 HTTP 响应，启动期间无需把登录密钥写入日志。"""
    opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
    for port in PORTS:
        suffix = "/api/status" if port == 8888 else "/"
        request = urllib.request.Request(f"http://127.0.0.1:{port}{suffix}")
        if port == 8888:
            request.add_header("Authorization", "token " + TOKEN.read_text().strip())
        with opener.open(request, timeout=3) as response:
            content = response.read()
            if response.status != 200 or not content:
                raise RuntimeError(f"HTTP {response.status} on {port}")
            if port != 8888 and b"ELEC5660 Simulator" not in content:
                raise RuntimeError(f"Unexpected simulator response on {port}")


def links():
    for _ in range(60):
        try:
            ready()
            break
        except (OSError, RuntimeError, TimeoutError):
            time.sleep(1)
    else:
        raise SystemExit("服务启动失败，使用 ./learn logs 查看容器输出。")
    base = os.environ.get("LAB_PORT", "8888")
    address = f"http://127.0.0.1:{base}/lab/tree/learning"
    print("第 1 讲", f"{address}/lecture-01/lecture-01.ipynb?token={TOKEN.read_text().strip()}")
    print("全部讲义", address, "（先用上面的链接登录）")
    for i in range(1, 4):
        print(f"P1.{i}", f"http://127.0.0.1:{os.environ.get(f'P1{i}_PORT', 8080 + i)}")


def serve():
    Path.home().mkdir(parents=True, exist_ok=True)
    TOKEN.write_text(secrets.token_urlsafe(32))
    TOKEN.chmod(0o600)
    # 自带令牌验证。宿主机侧的端口仅发布在 127.0.0.1。
    options = [
        sys.executable,
        "-m",
        "jupyterlab",
        "--no-browser",
        "--ip=" + os.environ.get("ELEC_BIND", "0.0.0.0"),
        "--port=8888",
        "--ServerApp.port_retries=0",
        f"--ServerApp.root_dir={ROOT}",
        "--ServerApp.open_browser=False",
        "--ServerApp.log_level=WARN",
    ]
    if os.getuid() == 0:
        options.append("--allow-root")
    procs = []

    def stop(*_):
        raise SystemExit(0)

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    try:
        procs.append(
            subprocess.Popen(
                options, cwd=ROOT, env={**os.environ, "JUPYTER_TOKEN_FILE": str(TOKEN)}
            )
        )
        for phase in range(1, 4):
            procs.append(subprocess.Popen([sys.executable, __file__, "app", str(phase)]))
        while True:
            for port, child in zip(PORTS, procs):
                if child.poll() is not None:
                    raise SystemExit(f"端口 {port} 的服务已退出，返回值 {child.returncode}")
            time.sleep(1)
    finally:
        for child in procs:
            if child.poll() is None:
                child.terminate()
        for child in procs:
            try:
                child.wait(timeout=5)
            except subprocess.TimeoutExpired:
                child.kill()
                child.wait()


if __name__ == "__main__":
    cmd = sys.argv[1] if len(sys.argv) > 1 else "serve"
    if cmd == "app":
        app(int(sys.argv[2]))
    else:
        {"serve": serve, "links": links, "ready": ready}[cmd]()
