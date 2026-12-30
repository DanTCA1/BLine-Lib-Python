import json
from typing import cast

import pytest

from bline.path import (
    DefaultGlobalConstraints,
    DriveDirection,
    HandoffMode,
    JsonPathCodec,
    Path,
    PreparedPath,
    ProjectDefaults,
    TranslationTarget,
    Waypoint,
)


@pytest.fixture
def writeConfig(tmp_path):
    def _write(jsonStr: str):
        configFile = tmp_path / "config.json"
        configFile.write_text(jsonStr, encoding="utf-8")
        return tmp_path
    
    return _write

@pytest.mark.parametrize("invalid", [
    '"handoff_mode":"typo"',
    '"tank_drive_direction":false'
])
def testRejectedLoadsCannotPublishProjectDefaults(writeConfig, invalid):
    projectPath = writeConfig("{}")
    Path.setProjectDefaults(Path.loadProjectDefaults(projectPath))
    
    existing = Path([TranslationTarget.fromXY(1.0, 0.0)])
    before = existing.getDefaultGlobalConstraints().maxVelocityMetersPerSec
    Path.setDefaultHandoffMode(HandoffMode.RADIUS)
    writeConfig('{"kinematic_constraints":{"default_max_velocity_meters_per_sec":9,"default_handoff_mode":"progress"}}')
    
    pathsDir = projectPath / "paths"
    pathsDir.mkdir(parents=True, exist_ok=True)
    
    body = '"path_elements":[{"type":"translation","x_meters":1,"y_meters":0}]'
    
    (pathsDir / "Rejected.json").write_text(f"{{{body}, {invalid}}}", encoding="utf-8")
    
    with pytest.raises(ValueError):
        Path.fromJsonFile(projectPath, "Rejected")
    
    assert existing.getDefaultGlobalConstraints().maxVelocityMetersPerSec == before
    assert Path.getDefaultHandoffMode() == HandoffMode.RADIUS
    
    with pytest.raises(ValueError):
        Path.fromJson(
            f'{{{body},"default_global_constraints":{{"default_max_velocity_meters_per_sec":9}}, {invalid}}}',
            existing.getDefaultGlobalConstraints()
        )
    
    assert existing.getDefaultGlobalConstraints().maxVelocityMetersPerSec == before

@pytest.mark.parametrize("entries, fields", [
    ('{"value":"slow","start_ordinal":0,"end_ordinal":1}', "value"),
    ('{"value":1,"start_ordinal":1.9,"end_ordinal":2}', "start_ordinal")
    # Python doesn't have a "max integer" so the test for it has been removed
])
def testMalformedPresentConstraintFieldsReportTheirLocation(writeConfig, entries, fields):
    projectPath = writeConfig("{}")
    
    pathsDir = projectPath / "paths"
    pathsDir.mkdir(parents=True, exist_ok=True)
    
    body = '"path_elements":[{"type":"translation","x_meters":1,"y_meters":0}]'
    body += f', "constraints":{{"max_velocity_meters_per_sec":[{entries}]}}'
    
    (pathsDir / "Bad limit.json").write_text(f"{{{body}}}", encoding="utf-8")
    
    with pytest.raises(ValueError) as e:
        Path.fromJsonFile(projectPath, "Bad limit")
    
    assert f"Bad limit.json: constraints.max_velocity_meters_per_sec[0].{fields}" in str(e.value)

def testPublicLoaderReadsTankDirectionWithLegacyFallbackAndContextualErrors(writeConfig):
    projectPath = writeConfig("{}")
    
    pathsDir = projectPath / "paths"
    pathsDir.mkdir(parents=True, exist_ok=True)
    path = pathsDir / "Score Left.json"
    
    elements = '"path_elements":[{"type":"waypoint","translation_target":{"x_meters":1,"y_meters":2},"rotation_target":{"rotation_radians":0.7}}]'
    path.write_text(f"{{{elements}}}", encoding="utf-8")
    
    assert (
        Path.fromJsonFile(projectPath, "Score Left").getTankDriveDirection()
        == DriveDirection.FORWARD
    )
    
    path.write_text(
        f'{{"tank_drive_direction":"backward",{elements}}}',
        encoding="utf-8"
    )
    backward = Path.fromJsonFile(projectPath, "Score Left")
    assert backward.getTankDriveDirection() == DriveDirection.BACKWARD
    assert (
        cast(Waypoint, backward.getPathElements()[0]).rotationTarget.rotation.radians()
        == pytest.approx(0.7)
    )
    
    transformed = backward.copy().setFlipped(True).setMirrored(True)
    assert transformed.getTankDriveDirection() == DriveDirection.BACKWARD
    transformed.setTankDriveDirection(DriveDirection.FORWARD)
    assert backward.getTankDriveDirection() == DriveDirection.BACKWARD
    
    path.write_text(
        f'{{"tank_drive_direction":"forward",{elements}}}',
        encoding="utf-8"
    )
    assert (
        Path.fromJsonFile(projectPath, "Score Left").getTankDriveDirection()
        == DriveDirection.FORWARD
    )
    assert (
        backward.getTankDriveDirection()
        == DriveDirection.BACKWARD
    ), "Loaded paths do not reread their files"
    
    for invalid in ['"reverse"', '"FORWARD"', "null", "false", "1", "{}"]:
        path.write_text(
            f'{{"tank_drive_direction":{invalid},{elements}}}',
            encoding="utf-8"
        )
        with pytest.raises(ValueError) as e:
            Path.fromJsonFile(projectPath, "Score Left")
        assert "Score Left.json: tank_drive_direction" in str(e.value)

def testPublicLoaderPreservesHandoffOverridesAndIdentifiesMalformedFields(writeConfig):
    projectPath = writeConfig('{"kinematic_constraints":{"default_handoff_mode":"progress"}}')
    pathsDir = projectPath / "paths"
    pathsDir.mkdir(parents=True, exist_ok=True)
    file = pathsDir / "Score Left.json"
    
    file.write_text(
        """
        {
            "handoff_mode":"radius", "path_elements":[
                {"type":"translation", "x_meters":1, "y_meters":2,
                "handoff_mode":"progress", "intermediate_handoff_radius_meters":0.3}
            ]
        }
        """,
        encoding="utf-8"
    )
    path = Path.fromJsonFile(projectPath, "Score Left")
    assert path.getDefaultHandoffMode() == HandoffMode.PROGRESS
    assert path.getHandoffMode() == HandoffMode.RADIUS
    target = cast(TranslationTarget, path.getPathElements()[0])
    assert target.handoffMode == HandoffMode.PROGRESS
    assert target.intermediateHandoffRadiusMeters == 0.3
    assert Path.fromJsonFile(projectPath, "Score Left").isValid()
    
    file.write_text(
        """
        {"path_elements":[{"type":"translation","y_meters":2}]}
        """,
        encoding="utf-8"
    )
    with pytest.raises(ValueError) as e:
        Path.fromJsonFile(projectPath, "Score Left")
        
    assert "Score Left.json" in str(e.value)
    assert "element 1.translation.x_meters is missing" in str(e.value)
    
    file.write_text(
        """
        {"handoff_mode":"typo", "path_elements":[{"type":"translation","x_meters":1,"y_meters":2}]}
        """,
        encoding="utf-8"
    )
    
    with pytest.raises(ValueError) as e:
        Path.fromJsonFile(projectPath, "Score Left")
        
    assert "handoff_mode" in str(e.value)
    
    writeConfig("{}")
    Path.setProjectDefaults(Path.loadProjectDefaults(projectPath))
    assert (
        Path.getDefaultHandoffMode() == HandoffMode.RADIUS
    ), "Old projects retain radius behavior"

def testprojectDefaultsLoadWithoutSideEffectsAndApplyTogetherToSubsequentExecutions(writeConfig):
    original = DefaultGlobalConstraints(4.0, 3.0, 180.0, 360.0, 0.1, 2.0, 0.3)
    Path.setProjectDefaults(ProjectDefaults(original, HandoffMode.RADIUS))
    
    path = Path([TranslationTarget.fromXY(1.0, 2.0)])
    active = PreparedPath.create(path, None, None)
    projectPath = writeConfig('{"kinematic_constraints":{"default_max_velocity_meters_per_sec":2,"default_handoff_mode":"progress"}}')
    
    loaded = Path.loadProjectDefaults(projectPath)
    assert loaded.constraints.maxVelocityMetersPerSec == 2.0
    assert loaded.handoffMode == HandoffMode.PROGRESS
    assert Path.loadGlobalConstraints(projectPath).maxVelocityMetersPerSec == 2.0
    assert path.getDefaultGlobalConstraints().maxVelocityMetersPerSec == 4.0
    assert path.getDefaultHandoffMode() == HandoffMode.RADIUS
    
    Path.setProjectDefaults(loaded)
    next = PreparedPath.create(path, None, None)
    assert next.defaults.maxVelocityMetersPerSec == 2.0
    assert next.handoffMode == HandoffMode.PROGRESS
    assert active.defaults.maxVelocityMetersPerSec == 4.0
    assert active.handoffMode == HandoffMode.RADIUS
    
    Path.setDefaultGlobalConstraints(original)
    assert (
        Path.getDefaultHandoffMode() == HandoffMode.PROGRESS
    ), "Numeric-only setter preserves mode"
    writeConfig('{"default_handoff_mode":"typo"}')
    with pytest.raises(ValueError):
        Path.loadProjectDefaults(projectPath)
    
    assert path.getDefaultGlobalConstraints().maxVelocityMetersPerSec == 4.0
    assert path.getDefaultHandoffMode() == HandoffMode.PROGRESS
    Path.setDefaultHandoffMode(HandoffMode.RADIUS)

def testLoadGlobalConstraintsSupportsKinematicConstraintsSchema(writeConfig):
    projectPath = writeConfig(
        """
        {
            "gui": {
                "robot": {
                    "length_meters": 0.8,
                    "width_meters": 0.7
                }
            },
            "kinematic_constraints": {
                "default_max_velocity_meters_per_sec": 5.1,
                "default_max_acceleration_meters_per_sec2": 6.2,
                "default_max_velocity_deg_per_sec": 710.0,
                "default_max_acceleration_deg_per_sec2": 1410.0,
                "default_end_translation_tolerance_meters": 0.08,
                "default_end_rotation_tolerance_deg": 1.9,
                "default_intermediate_handoff_radius_meters": 0.33
            }
        }
        """
    )
    
    constraints = JsonPathCodec.loadGlobalConstraints(projectPath)
    
    assert constraints.maxVelocityMetersPerSec == pytest.approx(5.1)
    assert constraints.maxAccelerationMetersPerSec2 == pytest.approx(6.2)
    assert constraints.maxVelocityDegPerSec == pytest.approx(710.0)
    assert constraints.maxAccelerationDegPerSec2 == pytest.approx(1410.0)
    assert constraints.endTranslationToleranceMeters == pytest.approx(0.08)
    assert constraints.endRotationToleranceDeg == pytest.approx(1.9)
    assert constraints.intermediateHandoffRadiusMeters == pytest.approx(0.33)

def testLoadGlobalConstraintsFallsBackToRecursiveAliasLookup(writeConfig):
    projectPath = writeConfig(
        """
        {
            "future": {
                "layout": {
                    "profile": {
                        "max_velocity_meters_per_sec": 3.2,
                        "max_acceleration_meters_per_sec2": 4.4,
                        "max_velocity_deg_per_sec": 620.0,
                        "max_acceleration_deg_per_sec2": 1300.0,
                        "end_translation_tolerance_meters": 0.04,
                        "end_rotation_tolerance_deg": 2.3,
                        "intermediate_handoff_radius_meters": 0.27
                    }
                }
            }
        }
        """
    )
    
    constraints = JsonPathCodec.loadGlobalConstraints(projectPath)
    
    assert constraints.maxVelocityMetersPerSec == pytest.approx(3.2)
    assert constraints.maxAccelerationMetersPerSec2 == pytest.approx(4.4)
    assert constraints.maxVelocityDegPerSec == pytest.approx(620.0)
    assert constraints.maxAccelerationDegPerSec2 == pytest.approx(1300.0)
    assert constraints.endTranslationToleranceMeters == pytest.approx(0.04)
    assert constraints.endRotationToleranceDeg == pytest.approx(2.3)
    assert constraints.intermediateHandoffRadiusMeters == pytest.approx(0.27)

def testLoadGlobalConstraintsPrefersKinematicConstraintsOverLegacyTopLevelValues(writeConfig):
    projectPath = writeConfig(
        """
        {
            "default_max_velocity_meters_per_sec": 1.0,
            "default_max_acceleration_meters_per_sec2": 1.1,
            "default_max_velocity_deg_per_sec": 100.0,
            "default_max_acceleration_deg_per_sec2": 110.0,
            "default_end_translation_tolerance_meters": 0.2,
            "default_end_rotation_tolerance_deg": 9.0,
            "default_intermediate_handoff_radius_meters": 0.9,
            "kinematic_constraints": {
                "default_max_velocity_meters_per_sec": 5.6,
                "default_max_acceleration_meters_per_sec2": 7.7,
                "default_max_velocity_deg_per_sec": 780.0,
                "default_max_acceleration_deg_per_sec2": 1550.0,
                "default_end_translation_tolerance_meters": 0.03,
                "default_end_rotation_tolerance_deg": 1.2,
                "default_intermediate_handoff_radius_meters": 0.25
            }
        }
        """
    )
    
    constraints = JsonPathCodec.loadGlobalConstraints(projectPath)
    
    assert constraints.maxVelocityMetersPerSec == pytest.approx(5.6)
    assert constraints.maxAccelerationMetersPerSec2 == pytest.approx(7.7)
    assert constraints.maxVelocityDegPerSec == pytest.approx(780.0)
    assert constraints.maxAccelerationDegPerSec2 == pytest.approx(1550.0)
    assert constraints.endTranslationToleranceMeters == pytest.approx(0.03)
    assert constraints.endRotationToleranceDeg == pytest.approx(1.2)
    assert constraints.intermediateHandoffRadiusMeters == pytest.approx(0.25)

def testLoadPathFindsNestedConstraintKeysWithoutConstraintsBlock():
    jsonDict = json.loads(
        """
        {
            "path_elements": [
                { "type": "translation", "x_meters": 0.0, "y_meters": 0.0 },
                { "type": "translation", "x_meters": 2.0, "y_meters": 0.0 }
            ],
            "future": {
                "constraints_bundle": {
                    "max_velocity_meters_per_sec": [
                        { "value": 2.5, "start_ordinal": 0, "end_ordinal": 1 }
                    ],
                    "max_acceleration_meters_per_sec2": [
                        { "value": 3.5, "start_ordinal": 0, "end_ordinal": 1 }
                    ],
                    "max_velocity_deg_per_sec": [
                        { "value": 400.0, "start_ordinal": 0, "end_ordinal": 1 }
                    ],
                    "max_acceleration_deg_per_sec2": [
                        { "value": 900.0, "start_ordinal": 0, "end_ordinal": 1 }
                    ],
                    "min_velocity_meters_per_sec": [
                        { "value": 0.7, "start_ordinal": 0, "end_ordinal": 1 }
                    ],
                    "min_velocity_deg_per_sec": [
                        { "value": 55.0, "start_ordinal": 0, "end_ordinal": 1 }
                    ],
                    "end_translation_tolerance_meters": 0.06,
                    "end_rotation_tolerance_deg": 2.7
                }
            }
        }
        """
    )
    
    path = JsonPathCodec.buildPathFromJson(
        jsonDict,
        DefaultGlobalConstraints(4.0, 6.0, 720.0, 1440.0, 0.05, 2.0, 0.2)
    )
    constraints = path.getPathConstraints()
    
    assert constraints.maxVelocityMetersPerSec is not None
    assert constraints.maxAccelerationMetersPerSec2 is not None
    assert constraints.maxVelocityDegPerSec is not None
    assert constraints.maxAccelerationDegPerSec2 is not None
    assert constraints.minVelocityMetersPerSec is not None
    assert constraints.minVelocityDegPerSec is not None
    assert constraints.endTranslationToleranceMeters is not None
    assert constraints.endRotationToleranceDeg is not None
    assert constraints.maxVelocityMetersPerSec[0].value == pytest.approx(2.5)
    assert constraints.maxAccelerationMetersPerSec2[0].value == pytest.approx(3.5)
    assert constraints.maxVelocityDegPerSec[0].value == pytest.approx(400.0)
    assert constraints.maxAccelerationDegPerSec2[0].value == pytest.approx(900.0)
    assert constraints.minVelocityMetersPerSec[0].value == pytest.approx(0.7)
    assert constraints.minVelocityDegPerSec[0].value == pytest.approx(55.0)
    assert constraints.endTranslationToleranceMeters == pytest.approx(0.06)
    assert constraints.endRotationToleranceDeg == pytest.approx(2.7)

def testLoadGlobalConstraintsFallsBackWhenSomeKeysMissing(writeConfig):
    projectPath = writeConfig(
        """
        {
            "kinematic_constraints": {
                "default_max_velocity_meters_per_sec": 6.0
            }
        }
        """
    )

    constraints = JsonPathCodec.loadGlobalConstraints(projectPath)

    assert constraints.maxVelocityMetersPerSec == pytest.approx(6.0)
    assert constraints.maxAccelerationMetersPerSec2 == pytest.approx(7.0)
    assert constraints.maxVelocityDegPerSec == pytest.approx(720.0)
    assert constraints.maxAccelerationDegPerSec2 == pytest.approx(1500.0)
    assert constraints.endTranslationToleranceMeters == pytest.approx(0.03)
    assert constraints.endRotationToleranceDeg == pytest.approx(2.0)
    assert constraints.intermediateHandoffRadiusMeters == pytest.approx(0.2)
