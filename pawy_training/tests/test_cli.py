"""Smoke tests for the CLI entry point."""


def test_cli_help_exits_cleanly():
    """The CLI should parse --help without crashing."""
    import subprocess
    import sys

    result = subprocess.run(
        [sys.executable, "-m", "pawy.cli", "--help"],
        capture_output=True,
        text=True,
    )
    assert result.returncode == 0
    assert "Pawy" in result.stdout
