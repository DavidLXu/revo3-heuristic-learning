# revo3-heuristic-learning

A **103-byte** controller (weights included, zero neural networks) for 21-DoF dexterous in-hand sphere rotation in MuJoCo on the **BrainCo Revo3** hand.

<p align="center">
  <img src="demo.gif" width="520" alt="103-byte Revo3 sphere rotation in MuJoCo" />
</p>

```python
from numpy import*
d.ctrl=.5+[3,sin(t:=8*d.time),cos(t)]@([*b"8go.7,;GG[LI)|W^U{+ip"]**c_[15:18])*3e-20
```

## Quickstart

```bash
pip install mujoco numpy
python viewer.py    # Interactive 3D MuJoCo GUI (works on macOS / Linux / Windows)
python minimal.py   # Exact 7-line headless loop shown above
```

## How It Works

1. **Quadrature Finger-Gaiting Wave (`PySR`)**: SVD + symbolic regression (`PySR`) on an 85-parameter CMA-ES teacher distills the 21-joint motion into an orthogonal elliptic basis `[3, sin(8t), cos(8t)]` — each finger presses into the sphere while sweeping tangentially, then lifts slightly on the return stroke.
2. **1 Byte / Joint Weights (`int64` Overflow)**: Raising the 21-byte ASCII literal `b"8go.7,;GG[LI)|W^U{+ip"` to powers `c_[15:18]` wraps in signed 64-bit integer arithmetic ($\bmod\ 2^{64}$), hashing each single byte into 3 uncorrelated joint parameters `(grasp_pose, a_sin, a_cos)` for all 21 actuators (`63` continuous parameters total), refined via discrete coordinate search in MuJoCo.
3. **Stability**: Starts directly from `mj_resetData`, maintains continuous rolling contact (`0%` airborne frames), achieves `5.74` full revolutions in `20s`, and survives `10/10` random `±3 mm` initial 3D ball perturbations.

## Credits

- Inspired by [@MilesCranmer](https://github.com/MilesCranmer)'s 154-byte MNIST classifier and [PySR](https://github.com/MilesCranmer/PySR).
- Pre-identified 21-DoF Revo3 MJCF dynamics and meshes from [BrainCoTech/RevoSysID](https://github.com/BrainCoTech/RevoSysID) (MIT License).
