"""Simulation controllers that write into mujoco.MjData.ctrl each step."""

from __future__ import annotations

import numpy as np


class Controller:
    """Called once per simulation step to fill data.ctrl."""

    def compute(self, model, data) -> None:
        """Write control signals into data.ctrl in-place. Must be fast."""
        raise NotImplementedError

    def reset(self, model, data) -> None:
        """Called when simulation resets or mode switches."""


class ZeroController(Controller):
    """No control input. Arm falls under gravity."""

    def compute(self, model, data) -> None:
        data.ctrl[:] = 0.0


class GravityCompController(Controller):
    """Feedforward gravity compensation using MuJoCo qfrc_bias."""

    def __init__(self, kd_damping: float = 0.8):
        self.kd_damping = kd_damping

    def compute(self, model, data) -> None:
        gravity_torque = data.qfrc_bias.copy()
        gear = model.actuator_gear[:, 0]
        damp = -self.kd_damping * data.qvel
        count = min(model.nu, model.nv, len(data.ctrl), len(gear))

        for i in range(count):
            if abs(float(gear[i])) < 1e-9:
                data.ctrl[i] = 0.0
            else:
                data.ctrl[i] = float((gravity_torque[i] + damp[i]) / gear[i])

            lo = model.actuator_ctrlrange[i, 0]
            hi = model.actuator_ctrlrange[i, 1]
            data.ctrl[i] = float(max(lo, min(hi, data.ctrl[i])))

        if count < len(data.ctrl):
            data.ctrl[count:] = 0.0

    def reset(self, model, data) -> None:
        data.ctrl[:] = 0.0
        data.qvel[:] = 0.0


class PinocchioGravityCompController(Controller):
    """Gravity compensation using Pinocchio for SIL validation."""

    GEAR = np.array([80.0, 100.0, 100.0, 30.0, 5.0])

    def __init__(self, urdf_path: str, kd_damping: float = 0.8) -> None:
        self.kd_damping = kd_damping
        self._ready = False
        self._pin = None
        self._pin_model = None
        self._pin_data = None

        try:
            import pinocchio as pin  # type: ignore[import]

            self._pin = pin
            self._pin_model = pin.buildModelFromUrdf(urdf_path)
            self._pin_data = self._pin_model.createData()
            self._ready = True
        except ImportError:
            print(
                "[PinocchioGravityCompController] WARNING: pinocchio not installed. "
                "Install with: pip install pin. Controller will apply zero torque."
            )
        except Exception as exc:  # noqa: BLE001 - controller must degrade cleanly
            print(
                f"[PinocchioGravityCompController] WARNING: failed to load URDF "
                f"'{urdf_path}': {exc}. Controller will apply zero torque."
            )

    @property
    def is_ready(self) -> bool:
        return self._ready

    def compute(self, model, data) -> None:
        if not self._ready or self._pin is None or self._pin_model is None or self._pin_data is None:
            data.ctrl[:] = 0.0
            return
        if self._pin_model.nq > len(data.qpos) or self._pin_model.nv > len(data.qvel):
            data.ctrl[:] = 0.0
            return

        q = data.qpos[: self._pin_model.nq].copy()
        dq = data.qvel[: self._pin_model.nv].copy()

        try:
            self._pin.computeGeneralizedGravity(self._pin_model, self._pin_data, q)
            tau_gravity = self._pin_data.g.copy()
        except Exception as exc:  # noqa: BLE001 - keep simulation running
            print(f"[PinocchioGravityCompController] compute error: {exc}")
            data.ctrl[:] = 0.0
            return

        tau_damp = -self.kd_damping * dq
        count = min(model.nu, len(data.ctrl), len(tau_gravity), len(tau_damp), len(self.GEAR))
        for i in range(count):
            if abs(float(self.GEAR[i])) < 1e-9:
                data.ctrl[i] = 0.0
            else:
                data.ctrl[i] = float((tau_gravity[i] + tau_damp[i]) / self.GEAR[i])

            lo = model.actuator_ctrlrange[i, 0]
            hi = model.actuator_ctrlrange[i, 1]
            data.ctrl[i] = float(np.clip(data.ctrl[i], lo, hi))

        if count < len(data.ctrl):
            data.ctrl[count:] = 0.0

    def reset(self, model, data) -> None:
        data.ctrl[:] = 0.0
        data.qvel[:] = 0.0


MujocoGravityCompController = GravityCompController
