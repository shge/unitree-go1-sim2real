#!/usr/bin/env python3
from __future__ import annotations

import argparse
import pathlib
import sys
import time
from typing import Callable, Dict, List, Tuple

import numpy as np
import torch

sys.path.append("../lib/python/amd64")
import robot_interface as sdk  # type: ignore

POS_STOP_F: float = 1e9
VEL_STOP_F: float = 16000.0
TORQUE_LIMIT: float = 33.0
DT: float = 0.002
LOWLEVEL = 0xFF


def quat_conj(q: torch.Tensor) -> torch.Tensor:
    w, x, y, z = q
    return torch.tensor([w, -x, -y, -z], dtype=torch.float32)


def quat_mul(a: torch.Tensor, b: torch.Tensor) -> torch.Tensor:
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return torch.tensor(
        [
            aw * bw - ax * bx - ay * by - az * bz,
            aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
        ],
        dtype=torch.float32,
    )


def quat_rotate_inv(q: torch.Tensor, v: torch.Tensor) -> torch.Tensor:
    return quat_mul(
        quat_conj(q), quat_mul(torch.tensor([0.0, *v], dtype=torch.float32), q)
    )[1:]


def build_obs(state: sdk.LowState, last_action: np.ndarray) -> torch.Tensor:
    q = np.array([state.motorState[i].q for i in range(12)], dtype=np.float32)
    dq = np.array([state.motorState[i].dq for i in range(12)], dtype=np.float32)
    quat = torch.tensor(state.imu.quaternion, dtype=torch.float32)
    proj_g = quat_rotate_inv(
        quat, torch.tensor([0.0, 0.0, -1.0], dtype=torch.float32)
    ).numpy()
    return torch.from_numpy(
        np.concatenate([proj_g, q, dq, last_action]).astype(np.float32)
    )


def apply_torque(cmd: sdk.LowCmd, tau: np.ndarray) -> None:
    for i in range(12):
        m = cmd.motorCmd[i]
        m.q = POS_STOP_F
        m.dq = VEL_STOP_F
        m.Kp = 0.0
        m.Kd = 0.0
        m.tau = float(np.clip(tau[i], -TORQUE_LIMIT, TORQUE_LIMIT))


def strip_prefix(
    state: Dict[str, torch.Tensor], prefixes: Tuple[str, ...]
) -> Dict[str, torch.Tensor]:
    out: Dict[str, torch.Tensor] = {}
    for k, v in state.items():
        for p in prefixes:
            if k.startswith(p):
                k = k[len(p) :]
                break
        out[k] = v
    return out


def build_sequential(weights: List[torch.Tensor]) -> torch.nn.Sequential:
    dims: List[int] = [weights[0].shape[1]] + [w.shape[0] for w in weights]
    layers: List[torch.nn.Module] = []
    for i in range(len(dims) - 2):
        layers.append(torch.nn.Linear(dims[i], dims[i + 1]))
        layers.append(torch.nn.Tanh())
    layers.append(torch.nn.Linear(dims[-2], dims[-1]))
    return torch.nn.Sequential(*layers)


def load_policy(path: pathlib.Path) -> torch.jit.ScriptModule:
    if path.is_dir():
        ckpt = torch.load(path / "data.pkl", map_location="cpu")
        state = ckpt.get("model_state_dict", ckpt.get("policy_state_dict", ckpt))
    else:
        try:
            return torch.jit.load(str(path)).eval()
        except RuntimeError as e:
            if "constants.pkl" not in str(e):
                raise
            ckpt = torch.load(path, map_location="cpu")
            state = ckpt.get("state_dict", ckpt)
    state = strip_prefix(state, ("actor.", "policy.", "module.", "net."))
    lin_keys = sorted(
        [k for k in state if k.endswith(".weight")], key=lambda s: int(s.split(".")[0])
    )
    mlp = build_sequential([state[k] for k in lin_keys])
    mlp.load_state_dict(state, strict=False)
    mlp.eval()
    return torch.jit.script(mlp)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--model", type=pathlib.Path, required=True)
    parser.add_argument("--robot-ip", default="192.168.123.10")
    parser.add_argument("--send-port", type=int, default=8080)
    parser.add_argument("--recv-port", type=int, default=8007)
    args = parser.parse_args()

    policy = load_policy(args.model)

    udp = sdk.UDP(LOWLEVEL, args.send_port, args.robot_ip, args.recv_port)
    safe = sdk.Safety(sdk.LeggedType.Go1)
    cmd = sdk.LowCmd()
    state = sdk.LowState()
    udp.InitCmdData(cmd)

    last_action = np.zeros(12, dtype=np.float32)

    while True:
        time.sleep(DT)
        udp.Recv()
        udp.GetRecv(state)
        obs = build_obs(state, last_action).unsqueeze(0)
        with torch.no_grad():
            tau = policy(obs).squeeze(0).cpu().numpy()
        apply_torque(cmd, tau)
        last_action = tau.astype(np.float32)
        safe.PowerProtect(cmd, state, 1)
        udp.SetSend(cmd)
        udp.Send()


if __name__ == "__main__":
    main()
