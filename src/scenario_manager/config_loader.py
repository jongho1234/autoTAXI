from pathlib import Path

import yaml


def load_config(config_path):
    """
    YAML 시나리오 설정을 읽는다.

    팀원이 주로 수정할 대상은 Python 코드가 아니라
    config/scenario.yaml 파일이다.
    """

    path = Path(config_path)

    if not path.exists():
        raise FileNotFoundError(f"Config file not found: {path}")

    with path.open("r", encoding="utf-8") as file:
        config = yaml.safe_load(file)

    if not isinstance(config, dict):
        raise ValueError("Scenario config must be a YAML dictionary.")

    return config
