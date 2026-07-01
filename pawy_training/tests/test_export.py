from pathlib import Path
from types import SimpleNamespace

import torch as th

from pawy.contracts import OBSERVATION_SIZE
from pawy.export import export_policy_to_onnx


class DeviceTrackingPolicy(th.nn.Module):
    def __init__(self) -> None:
        super().__init__()
        self.probe = th.nn.Linear(OBSERVATION_SIZE, 1)
        self.requested_devices: list[th.device] = []

    def to(self, *args: object, **kwargs: object) -> th.nn.Module:
        result = super().to(*args, **kwargs)
        if args:
            self.requested_devices.append(th.device(args[0]))
        elif "device" in kwargs:
            self.requested_devices.append(th.device(kwargs["device"]))
        return result


def test_export_moves_policy_and_dummy_observation_to_cpu(
    monkeypatch, tmp_path: Path
) -> None:
    policy = DeviceTrackingPolicy()
    captured: dict[str, object] = {}

    def fake_export(
        module: th.nn.Module,
        dummy_observation: th.Tensor,
        output_path: str,
        **kwargs: object,
    ) -> None:
        captured["module"] = module
        captured["dummy_observation"] = dummy_observation
        Path(output_path).write_bytes(b"onnx")

    monkeypatch.setattr("pawy.export.th.onnx.export", fake_export)

    output_path = export_policy_to_onnx(
        SimpleNamespace(policy=policy),
        output_path=tmp_path / "policy.onnx",
        vec_normalize=None,
    )

    assert output_path == tmp_path / "policy.onnx"
    assert policy.requested_devices[-1] == th.device("cpu")
    assert captured["dummy_observation"].device == th.device("cpu")
    assert all(buffer.device == th.device("cpu") for buffer in captured["module"].buffers())
