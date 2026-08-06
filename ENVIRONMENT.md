# Environment

本目录只记录源机器环境，不包含 Isaac Sim、CUDA、驱动或 conda 环境本体。迁移到新机器时，目标机器应独立安装 Isaac Sim，并用 `tools/check_environment.py` 验证实际可用环境。

源机器记录：

- Isaac Sim: `environment/isaac_version.txt`
- Python: `environment/python_version.txt`
- Python packages: `environment/python_packages.txt`
- CUDA/driver: `environment/cuda.txt`
- GPU: `environment/gpu.txt`
- OS: `environment/os.txt`
- Summary: `environment/system_info.txt`

目标机器版本未知时，不要假设这些版本完全一致。先完成 `QUICK_START.md` 的检查，再运行任何验证脚本。
