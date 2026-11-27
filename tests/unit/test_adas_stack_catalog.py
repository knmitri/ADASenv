from pathlib import Path

from simulator.adas_stack_catalog import load_adas_stack_catalog, resolve_adas_executable


def test_adas_stack_catalog_resolves_command_templates(tmp_path):
    catalog = tmp_path / "catalog.json"
    catalog.write_text(
        """
        {
          "stacks": [
            {
              "id": "demo",
              "name": "Demo Stack",
              "executable": "build/Release/demo_bridge.exe",
              "args": ["--tcp-client", "--host", "{host}", "--port", "{port}"]
            }
          ]
        }
        """,
        encoding="utf-8",
    )

    stacks = load_adas_stack_catalog(catalog)
    command = stacks["demo"].command("127.0.0.1", 9001)

    assert command[0].endswith(str(Path("build/Release/demo_bridge.exe")))
    assert command[-4:] == ["--host", "127.0.0.1", "--port", "9001"]


def test_resolve_adas_executable_prefers_existing_configured_path(tmp_path):
    executable = tmp_path / "build" / "Release" / "tcp_json_sim_bridge.exe"
    executable.parent.mkdir(parents=True, exist_ok=True)
    executable.write_bytes(b"exe")
    assert resolve_adas_executable(executable) == executable


def test_resolve_adas_executable_falls_back_to_single_config_layout(tmp_path):
    configured = tmp_path / "build" / "Release" / "tcp_json_sim_bridge.exe"
    single_config = tmp_path / "build" / "tcp_json_sim_bridge.exe"
    single_config.parent.mkdir(parents=True, exist_ok=True)
    single_config.write_bytes(b"exe")
    assert resolve_adas_executable(configured) == single_config


def test_resolve_adas_executable_falls_back_to_multi_config_layout(tmp_path):
    configured = tmp_path / "build" / "tcp_json_sim_bridge.exe"
    multi_config = tmp_path / "build" / "Release" / "tcp_json_sim_bridge.exe"
    multi_config.parent.mkdir(parents=True, exist_ok=True)
    multi_config.write_bytes(b"exe")
    assert resolve_adas_executable(configured) == multi_config
