#!/usr/bin/env python3
"""Export the committed source tree for offline Ubuntu deployment."""
from hashlib import sha256
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory

ROOT = Path(__file__).resolve().parents[1]


def main():
    if not (ROOT / ".git").exists():
        raise SystemExit("请在本项目的 Git 仓库中打包")
    revision = subprocess.check_output(["git", "rev-parse", "--verify", "HEAD"], cwd=ROOT, text=True).strip()
    output = ROOT / "output/uav_inlet_ws.tar.gz"
    output.parent.mkdir(exist_ok=True)
    with TemporaryDirectory(dir=output.parent) as tmp:
        archive = Path(tmp) / output.name
        subprocess.run(["git", "-c", "tar.umask=0022", "archive", "--format=tar.gz",
                        "--prefix=uav_inlet_ws/", "-o", str(archive), revision], cwd=ROOT, check=True)
        checksum = sha256(archive.read_bytes()).hexdigest()
        signature = archive.with_suffix(".gz.sha256")
        signature.write_text(f"{checksum}  {output.name}\n", encoding="ascii")
        archive.replace(output)
        signature.replace(output.with_suffix(".gz.sha256"))
    print(f"Git {revision}  (仅包含已提交文件)")
    print(output, checksum)


if __name__ == "__main__":
    main()
