"""
配置加载器 — 从 YAML 文件读取参数, 合并默认值。
"""

import os
from pathlib import Path
from typing import Any

import yaml

_DEFAULT_CONFIG_PATH = Path(__file__).parent.parent / "config" / "params.yaml"


def load_config(path: str | Path | None = None) -> dict[str, Any]:
    """
    加载 YAML 配置文件。

    Args:
        path: 配置文件路径, None 则用默认

    Returns:
        参数字典 (已展开环境变量)
    """
    if path is None:
        path = _DEFAULT_CONFIG_PATH
    elif isinstance(path, str):
        path = Path(path)

    if not os.path.exists(str(path)):
        raise FileNotFoundError(f"Config not found: {path}")

    with open(str(path), 'r', encoding='utf-8') as f:
        config = yaml.safe_load(f)

    # 展开环境变量 (如 ${HOME}/rosbags)
    config = _expand_env_vars(config)
    return config


def _expand_env_vars(obj: Any) -> Any:
    """递归展开 ${VAR} 环境变量。"""
    if isinstance(obj, str):
        if obj.startswith("${") and obj.endswith("}"):
            var = obj[2:-1]
            return os.environ.get(var, obj)
        return obj
    elif isinstance(obj, dict):
        return {k: _expand_env_vars(v) for k, v in obj.items()}
    elif isinstance(obj, list):
        return [_expand_env_vars(item) for item in obj]
    return obj


def merge_config(base: dict, override: dict) -> dict:
    """深度合并配置字典, override 优先。"""
    result = base.copy()
    for k, v in override.items():
        if k in result and isinstance(result[k], dict) and isinstance(v, dict):
            result[k] = merge_config(result[k], v)
        else:
            result[k] = v
    return result
