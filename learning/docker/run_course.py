"""全量/单讲执行，保留源文件。每讲在单独进程中从空状态开始。"""

from __future__ import annotations

import argparse
import base64
import io
import json
import os
import shutil
import subprocess
import sys
import tempfile
import time
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime, timezone
from pathlib import Path

import nbformat as nb
from PIL import Image

LEARNING = Path(__file__).resolve().parents[1]
ROOT = LEARNING.parent
THIS = Path(__file__).resolve()
RUNS = LEARNING / "runs"


def inline_run(book):
    """单独的 IPython 解释器执行纯 Python 单元，无需启动服务器或开放端口。"""
    from IPython.core.interactiveshell import InteractiveShell
    from IPython.utils.capture import capture_output

    shell = InteractiveShell.instance()
    # 课程只使用 inline/Agg，没有 GUI 事件循环。
    shell.enable_gui = lambda gui=None: None
    for cell in book.cells:
        if cell.cell_type != "code":
            continue
        with capture_output() as capture:
            result = shell.run_cell(cell.source, store_history=True)
        if not result.success:
            print(f"失败单元 {cell.id}\n{cell.source}", file=sys.stderr)
            result.raise_error()
        cell.execution_count = result.execution_count
        for fd, name in [(capture.stdout, "stdout"), (capture.stderr, "stderr")]:
            if fd:
                cell.outputs.append(nb.v4.new_output("stream", name=name, text=fd))
        for item in capture.outputs:
            cell.outputs.append(
                nb.v4.new_output("display_data", data=item.data, metadata=item.metadata)
            )


def run_lesson(n, folder, kernel):
    title = f"lecture-{n:02}"
    source = LEARNING / title / f"{title}.ipynb"
    os.chdir(source.parent)
    book = nb.read(source, as_version=4)
    nb.validate(book)
    code = [c for c in book.cells if c.cell_type == "code"]
    expected = {
        k: sum(k in o.get("data", {}) for c in code for o in c.outputs)
        for k in ("image/png", "image/gif")
    }
    # 清空旧输出，防止把仓库里缓存的图片误认为是本次运行结果。
    for cell in code:
        cell.outputs = []
        cell.execution_count = None
    if kernel:
        from nbclient import NotebookClient

        NotebookClient(book, timeout=240, kernel_name="python3", allow_errors=False).execute()
    else:
        inline_run(book)
    counts = {"image/png": 0, "image/gif": 0}
    for cell in code:
        if cell.execution_count is None:
            raise RuntimeError(f"没有执行 {title} / {cell.id}")
        for out in cell.outputs:
            if out.output_type == "error":
                raise RuntimeError(f"{cell.id}: {out.evalue}")
            for mime in counts:
                payload = out.get("data", {}).get(mime)
                if payload is None:
                    continue
                image = Image.open(io.BytesIO(base64.b64decode(payload)))
                if image.format.lower() != mime.split("/")[-1]:
                    raise ValueError(f"{title}: 格式与 MIME 不匹配")
                if mime == "image/gif":
                    if image.n_frames < 2:
                        raise ValueError("动画只有一帧")
                    for frame in range(image.n_frames):
                        image.seek(frame)
                        image.load()
                else:
                    image.verify()
                counts[mime] += 1
    for mime, number in counts.items():
        if number < max(expected[mime], 1):
            raise RuntimeError(
                f"{title} 的 {mime} 数量异常，实际 {number}，预期 {expected[mime]}"
            )
    nb.validate(book)
    # 输出副本以运行目录为基准，让相对链接仍指向同一套源码和课件。
    import re

    for cell in book.cells:
        if cell.cell_type == "markdown":

            def link(m):
                href = m.group(1)
                if href.startswith(("#", "/")) or "://" in href:
                    return m.group(0)
                resource, sep, anchor = href.partition("#")
                return (
                    "]("
                    + os.path.relpath(source.parent / resource, folder)
                    + sep
                    + anchor
                    + ")"
                )

            cell.source = re.sub(r"\]\(([^)]+)\)", link, cell.source)
    nb.write(book, folder / source.name)
    counters = {
        "lesson": n,
        "cells": len(code),
        "png": counts["image/png"],
        "gif": counts["image/gif"],
    }
    (folder / f"{title}.json").write_text(json.dumps(counters, indent=2) + "\n")
    print(
        f"第 {n:02} 讲通过，{len(code)} 个代码格，{counts['image/png']} 张图，{counts['image/gif']} 段动画",
        flush=True,
    )


def replay(folder):
    """从三个模拟实验重建 92 个字段，逐个比较数值、形状和有限性。"""
    import numpy as np

    specs = [
        ("replay_planning.py", ["2"], "lecture-04/project1-phase2.npz"),
        ("replay_planning.py", ["3"], "lecture-05/project1-phase3.npz"),
        ("lecture-10/replay_lab3.py", [], "lecture-10/closed-loop-sample.npz"),
    ]
    totals = {}
    with tempfile.TemporaryDirectory() as tmp:
        scratch = Path(tmp) / "learning"
        (Path(tmp) / "assignments").symlink_to(ROOT / "assignments", target_is_directory=True)
        for filename, args, log in specs:
            path = scratch / filename
            (scratch / log).parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(LEARNING / filename, path)
            subprocess.run([sys.executable, str(path), *args], check=True)
            with (
                np.load(LEARNING / log, allow_pickle=False) as ref,
                np.load(scratch / log, allow_pickle=False) as test,
            ):
                if set(ref.files) != set(test.files):
                    raise ValueError(f"{log} 的字段集合不同")
                for k in ref.files:
                    a, b = ref[k], test[k]
                    if a.shape != b.shape or not np.isfinite(b).all():
                        raise ValueError(f"{log}/{k} 尺寸不符或存在非有限值")
                    # 位姿由高频非线性迭代得到，避免将不同 BLAS 的末位舍入误判为失败。
                    np.testing.assert_allclose(
                        b, a, rtol=1e-5, atol=1.1e-5, err_msg=f"{log}/{k}"
                    )
                totals[log] = len(ref.files)
            shutil.copyfile(scratch / log, folder / Path(log).name)
            print(f"{log} 的 {totals[log]} 个字段通过", flush=True)
    return totals


def main():
    Path.home().mkdir(parents=True, exist_ok=True)
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=["check", "run", "replay", "extract", "worker"])
    parser.add_argument("lectures", type=int, nargs="*", choices=None)
    parser.add_argument("--kernel", action="store_true", help="用独立的 Jupyter kernel 执行")
    parser.add_argument("--folder", type=Path, help=argparse.SUPPRESS)
    args = parser.parse_args()
    if any(i not in range(1, 11) for i in args.lectures) or len(set(args.lectures)) != len(
        args.lectures
    ):
        parser.error("讲次限 1–10，请不要重复")
    if args.mode == "worker":
        return run_lesson(args.lectures[0], args.folder, args.kernel)
    if args.mode != "run" and args.lectures:
        parser.error("指定单讲请使用 ./learn run 1")
    if not __debug__:
        parser.error("不可启用 Python -O，避免略过断言")
    RUNS.mkdir(exist_ok=True)
    out = Path(
        tempfile.mkdtemp(
            dir=RUNS, prefix=datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ-")
        )
    )
    print("本次结果保存在", out.relative_to(ROOT), flush=True)
    if args.mode == "extract":
        # 只写输出区，避免用其他 bag 覆盖仓库的教学数据。
        (out / "assignments").symlink_to(ROOT / "assignments", target_is_directory=True)
        (out / "learning").mkdir()
        script = out / "learning/extract_bag_samples.py"
        shutil.copyfile(LEARNING / script, script)
        subprocess.run([sys.executable, str(script), "/bags"], check=True)
        return
    summary = {
        "mode": args.mode,
        "engine": "ipykernel" if args.kernel else "ipython",
        "lessons": [],
    }
    # 保存参与比对的原生摘录，避免下一次回放覆盖本次结果的依据。
    if args.mode in ("run", "check"):
        native_path = os.environ.get("ELEC_NATIVE_SAMPLE")
        source = Path(native_path) if native_path else THIS.parent / "native-sample.npz"
        snapshot = out / "native-sample.npz"
        shutil.copyfile(source, snapshot)
        os.environ["ELEC_NATIVE_SAMPLE"] = str(snapshot)
        summary["native_sample"] = "custom" if native_path else "bundled"
        print("C++ 对照记录", source, flush=True)
    started = time.monotonic()
    if args.mode in ("replay", "check"):
        summary["simulator_fields"] = replay(out)
    if args.mode in ("run", "check"):
        chosen = args.lectures or list(range(1, 11))

        def worker(n):
            cmd = [sys.executable, str(THIS), "worker", str(n), "--folder", str(out)]
            if args.kernel:
                cmd.append("--kernel")
            subprocess.run(cmd, check=True, timeout=900)
            return json.loads((out / f"lecture-{n:02}.json").read_text())

        with ThreadPoolExecutor(max_workers=int(os.getenv("ELEC_JOBS", "2"))) as pool:
            summary["lessons"] = list(pool.map(worker, chosen))
    summary["seconds"] = round(time.monotonic() - started, 2)
    (out / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    print(f"通过，用时 {summary['seconds']} s，结果索引 {out.relative_to(ROOT)}/summary.json")


if __name__ == "__main__":
    main()
