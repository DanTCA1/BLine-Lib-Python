from dataclasses import dataclass

from bline.path import DefaultGlobalConstraints, HandoffMode


@dataclass(frozen=True)
class ProjectDefaults:
    """
    Immutable project defaults: numerical constraints and the fallback handoff
    mode. Loading this value does not change any path. Install it with 
    `Path.setProjectDefaults` to affect subsequent executions; active followers
    keep their existing snapshots.

    ```python
    defaults: ProjectDefaults = Path.loadProjectDefaults(autosDirectory)
    Path.setProjectDefaults(defaults)
    ```

    Attributes:
        constraints: numerical defaults shared by paths without explicit overrides
        handoffMode: fallback when neither the element nor path specifies a mode
    """
    
    constraints: DefaultGlobalConstraints
    handoffMode: HandoffMode
