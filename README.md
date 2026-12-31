<h1 align="center">BLine-Lib-Python</h1>

<p align="center">
  <a href="https://github.com/DanTCA1/BLine-Lib-Python/releases"><img src="https://img.shields.io/github/v/release/dantca1/BLine-Lib-Python?include_prereleases&sort=semver&filter=v2026.*&color=green" alt="Latest 2026 release"></a>
  <a href="https://github.com/DanTCA1/BLine-Lib-Python/blob/main/LICENSE"><img src="https://img.shields.io/badge/license-BSD--3--Clause-0f766e" alt="BSD 3-Clause License"></a>
</p>

**BLine** is a rapid point-to-point autonomous path planning and tracking library
for FIRST Robotics Competition. This repository is the Python (RobotPy) port of
the original [Java library](https://github.com/edanliahovetsky/BLine-Lib). It is
made by students for students and built around practical tuning, quick iteration,
and rapid empirical testing in time-constrained build-season environments.

> [!IMPORTANT]
> This is **BLine-Lib-Python** backported for **WPILib 2026 and Python 3.10 - 3.14**.
> Other releases, including 2027 prereleases, are listed in the [PyPI version history](https://pypi.org/project/BLine-Lib/#history).
> Expect instability or functional issues that may not be resolved.

**Quick links**

🚀 **[Open the editor](https://bline.run/)** — create, tune, preview, and export BLine paths in the browser.

🖥️ **[BLine Web](https://github.com/edanliahovetsky/BLine-Web)** — current web and desktop editor.

💬 **[Chief Delphi Thread](https://www.chiefdelphi.com/t/introducing-bline-a-new-rapid-polyline-autonomous-path-planning-suite/509778)** — discussion, feedback, and announcements.


<p align="center">
  <img src="https://github.com/DanTCA1/BLine-Lib-Python/blob/main/docs/readme/bline-web-demo.gif?raw=true" alt="BLine Web editor GUI demo" width="900">
  <br><br>
  <img src="https://github.com/DanTCA1/BLine-Lib-Python/blob/main/docs/readme/cone-demo.gif?raw=true" alt="BLine robot cone demo" width="900">
</p>

## Installation

Using **RobotPy 2026 and Python 3.10 - 3.14**, install the library via pip: 

```shell
pip install Bline-Lib==2026.*
```

> [!NOTE]
> Depending on your setup, you may need to replace `pip` with `pip3`, `python3 -m pip`, or `py -3 -m pip`.

## Quick Start

```python
from bline.commands import FollowPathV2
from bline.following import DriveType
from bline.path import Path
from wpimath.controller import PIDController

# Commands v3 is currently not supported by RobotPy.
# Use FollowPathV2.Builder and a Subsystem for Commands v2. 
# Both have the same robot callbacks and options.
paths: Builder = FollowPathV2.Builder(
    DriveType.SWERVE,
    drive,
    drive.getPose,
    drive.resetPose,
    drive.getMeasuredRobotRelativeVelocity,
    drive.driveRobotRelative,
    PIDController(5, 0, 0),  # distance: metres -> m/s
    PIDController(3, 0, 0),  # heading: radians -> rad/s
    PIDController(2, 0, 0)   # cross-track distance: metres -> m/s
).withDefaultShouldFlip()

path: Path = Path("score"); # deploy/autos/paths/score.json
auto: FollowPathV2 = paths.build(path).withPoseReset()
```

The gains above are examples; tune them for your robot. The reset callback is
required, but reset is only enabled on commands with `withPoseReset()`.
Robot-relative velocity feedback must come from measured motion.


### Rotation Override

For paths that need another system to own robot heading temporarily, such as
vision aiming while translating along a path, override the path follower's
rotational output:

```python
FollowPathV2.overrideRotation(
    shooterAimController.getOmegaRadiansPerSecond
    # or lambda: shooterAimController.getOmegaRadiansPerSecond()
)

# Later, when normal path rotation should resume:
FollowPathV2.clearRotationOverride()
```

Rotation overrides are shared by both command adapters: setting or clearing through either
affects both. The default override behavior bypasses BLine's rotational velocity and
acceleration constraints so the caller owns the final path-follower omega
command. If the supplied omega should still respect BLine's rotation limits,
use the explicit constrained mode:

```python
FollowPathV2.overrideRotation(
    shooterAimController.getOmegaRadiansPerSecond,
    FollowPathV2.RotationOverrideBehavior.RESPECT_CONSTRAINTS
)
```

### Command-Based Autos With Event Triggers

Register event commands during robot setup using the matching adapter:
`FollowPathV2.registerEventTrigger("intake", intakeCommand)` for v2. Commands are dispatched on
the next scheduler cycle and can outlive the path.

`BLineCommandsV2` retains the
proxy-based v2 composition helpers for autos whose events share mechanism
requirements.

### Field2d Visualization

BLine paths are polylines, so visualizing them on a WPILib `Field2d` widget (in
Elastic or Glass) needs no simulation. `BLineField` provides small helpers for
drawing a BLine path directly as a connected field object:

```python
from bline.field import BLineField
from wpilib import Field2d, SmartDashboard

field: Field2d = Field2d()
# Publish once during robot setup; Field2d updates its NetworkTables data.
SmartDashboard.putData("Field", field)

# Draw a planned path once. BLine assigns a stable unique field object name for
# this path instance and returns it if you want to inspect it.
objectName: str = BLineField.drawPath(field, myPath)

# Or choose the display slot yourself. BLine appends "Trajectory" if needed.
BLineField.drawPath(field, "ScoreTwo", myPath)
```

The no-name overload generates names like `"BLinePath0Trajectory"` per
`Field2d`, reusing the same name when called again with the same `Path` instance.
Explicit names are treated as user-owned display slots, so reusing
`"ScoreTwo"` updates `"ScoreTwoTrajectory"`. If you only need the raw polyline
points, use `myPath.getTranslations()`.

## Performance

### This section contains performance details for Java, they have not yet been verified for python.

The original holonomic follower was evaluated with randomized Monte Carlo trials in a WPILib physics
simulation, using Theta* for initial pathfinding and an Artificial Bee Colony
(ABC) optimizer to benchmark the system against PathPlanner.

| Measurement | Result |
| --- | --- |
| Path computation time | **97% reduction** |
| Cross-track error at waypoints | **66% reduction** |
| Total path tracking time | **2.6% decrease** compared to PathPlanner |

These historical results are not validation of the new 2027 tank controller.

Read the **[full white paper](https://docs.google.com/document/d/1Tc87YKWHtsEMEvmVDBD1Ww4e7vIUO2FyK3lwwuf-ZL4/edit?usp=sharing)**.

## Build From Source

To install as an editable package (edits made to source files apply dynamically):

```bash
pip install -e .
```

To install as a standard package (requires re-running to apply future edits):

```bash
pip install .
```

> [!NOTE]
> Depending on your setup, you may need to replace `pip` with `pip3`, `python3 -m pip`, or `py -3 -m pip`.

## License

BSD 3-Clause License. See [LICENSE](https://github.com/DanTCA1/BLine-Lib-Python/blob/main/LICENSE).
