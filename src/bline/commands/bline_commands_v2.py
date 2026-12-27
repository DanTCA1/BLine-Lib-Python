"""Command composition helpers that proxy child commands before delegating to WPILib.

This module mirrors the WPILib `commands2.cmd` methods that accept child
`Command` instances. Each supplied child command is wrapped with
`Command.asProxy()` before it is added to the WPILib composition. That
keeps the returned composition from owning all child command requirements for
its whole lifetime, while still letting WPILib schedule each child command
normally when that child actually runs.

This is useful when a path contains event triggers:

```python
from bline.commands.BlineCommandsV2 import sequence
from commands2 import Command

auto: Command = sequence(
    shooter.shoot().withTimeout(2.0),
    pathing.followPath("IntakeThroughDepot"),
    shooter.shoot()
)
```

Real requirement conflicts still exist. If two scheduled commands require
the same subsystem at the same time, WPILib's `commands2.CommandScheduler`
resolves that conflict normally.
"""

from collections.abc import Callable, Hashable

from commands2 import Command, DeferredCommand, Subsystem, cmd


def either(
    onTrue: Command,
    onFalse: Command,
    selector: Callable[[], bool]
) -> Command:
    """Runs one of two commands, based on the boolean selector function.
    
    Marker-safe counterpart to `commands2.cmd.either()`.
    
    The supplied branch commands are wrapped with `Command.asProxy()`
    before they are passed to WPILib. The returned conditional command does not
    inherit the proxied branch requirements; those requirements are claimed
    only when WPILib schedules the selected proxied command.
    
    Args:
        onTrue: the command to run if the selector function returns true
        onFalse: the command to run if the selector function returns false
        selector: the selector function
    Returns:
        a marker-safe conditional command
    """
    return cmd.either(_proxy(onTrue), _proxy(onFalse), selector)

def select(
    commands: dict[Hashable, Command],
    selector: Callable[[], Hashable]
) -> Command:
    """Runs one of several commands, based on the selector function.
    
    Marker-safe counterpart to `commands2.cmd.select()`.
    
    The supplied branch commands are wrapped with `Command.asProxy()`
    before they are passed to WPILib. The returned select command does not
    inherit the proxied branch requirements; those requirements are claimed
    only when WPILib schedules the selected proxied command.

    Args:
        selector: the selector function
        commands: map of commands to select from
    Returns:
        a marker-safe select command
    """
    return cmd.select(_proxyMap(commands), selector)

def defer(
    supplier: Callable[[], Command],
    *requirements: Subsystem
) -> Command:
    """
    Runs the command supplied by the supplier.

    Marker-safe counterpart to `commands2.deferredCommand()`.

    The supplied command is wrapped with `Command.asProxy()` before it is run
    by WPILib. The explicit `requirements` argument still belongs to the returned 
    deferred command, matching WPILib's deferred-command contract. The supplied 
    command's own requirements are claimed only when WPILib schedules the proxied command.

    Args:
        supplier: supplies the command to proxy and run when initialized
        requirements: requirements for the returned deferred command
    
    Returns:
        a marker-safe deferred command
    """
    if not callable(supplier):
        raise TypeError(f"Expected a callable returning a Command, got {supplier!r}")
    
    return DeferredCommand(lambda: cmd.none() if (command := supplier()) is None else command.as_proxy(), *requirements)

def deferredProxy(
    supplier: Callable[[], Command]
) -> Command:
    """
    Constructs a command that schedules the command returned from the supplier when initialized,
    and ends when it is no longer scheduled. The supplier is called when the command is
    initialized.

    Equivalent counterpart to `Commands.deferredProxy()` from java (no equivalent in python).

    The returned deferred proxy has no requirements; the supplied
    command's own requirements are claimed only when WPILib schedules the proxied command.

    Args:
        command: the command to defer
    Returns:
        a marker-safe deferred proxy command
    """
    if not callable(supplier):
        raise TypeError(f"Expected a callable returning a Command, got {supplier!r}")
    
    return DeferredCommand(lambda: cmd.none() if (command := supplier()) is None else command.as_proxy())

def sequence(
    *commands: Command
) -> Command:
    """
    Runs a sequence of commands, one after another.

    Marker-safe counterpart to `commands2.cmd.sequence()`.

    Each supplied command is wrapped with `Command.asProxy()` before it
    is passed to WPILib. The returned sequence does not inherit the proxied
    child requirements; those requirements are claimed only when WPILib schedules
    each proxied command.

    Args:
        commands: the commands to run in sequence
    Returns:
        a marker-safe sequential command group
    """
    return cmd.sequence(*_proxyAll(list(commands)))

def repeating_sequence(
    *commands: Command
) -> Command:
    """
    Runs a group of commands in series, one after the other. Once the last command
    ends, the group is restarted.

    Marker-safe counterpart to `commands2.cmd.repeating_sequence()`.

    Each supplied command is wrapped with `Command.asProxy()` before it
    is passed to WPILib. The returned sequence does not inherit the proxied
    child requirements; those requirements are claimed only when WPILib schedules
    each proxied command.

    Args:
        commands: commands to run in sequence repeatedly
    Returns:
        a marker-safe repeating sequential command group
    """
    return cmd.repeating_sequence(*_proxyAll(list(commands)))

def parallel(
    *commands: Command
) -> Command:
    """
    Runs a group of commands at the same time. Ends once all commands in the group
    finish.

    Marker-safe counterpart to `commands2.cmd.parallel()`.

    Each supplied command is wrapped with `Command.asProxy()` before it
    is passed to WPILib. The returned parallel group does not inherit the proxied
    child requirements; those requirements are claimed only when WPILib schedules
    each proxied command.

    Args:
        commands: commands to run in parallel
    Returns:
        a marker-safe parallel command group
    """
    return cmd.parallel(*_proxyAll(list(commands)))

def race(
    *commands: Command
) -> Command:
    """
    Runs a group of commands at the same time. Ends once any command in the
    group finishes, and cancels the others.

    Marker-safe counterpart to `commands2.cmd.race()`.

    Each supplied command is wrapped with `Command.asProxy()` before it
    is passed to WPILib. The returned race group does not inherit the proxied
    child requirements; those requirements are claimed only when WPILib schedules
    each proxied command.

    Args:
        commands: commands to run until the first command finishes
    Returns:
        a marker-safe parallel race group
    """
    return cmd.race(*_proxyAll(list(commands)))

def deadline(
    deadline: Command,
    *commands: Command
) -> Command:
    """
    Runs a group of commands at the same time. Ends once a specific command
    finishes, and cancels the others.

    Marker-safe counterpart to `commands2.cmd.deadline()`.

    The deadline and parallel commands are wrapped with `Command.asProxy()` before they
    are passed to WPILib. The returned deadline group does not inherit the proxied
    child requirements; those requirements are claimed only when WPILib schedules
    each proxied command.

    Args:
        deadline: the command that ends the group when it finishes
        commands: other commands to run with the deadline
    
    Returns:
        a marker-safe parallel deadline group
    """
    return cmd.deadline(_proxy(deadline), *_proxyAll(list(commands)))


# Helper methods
def _proxy(
    command: Command
) -> Command:
    if not isinstance(command, Command):
        raise TypeError(f"Expected a Command, got {command!r}")
    return command.as_proxy()

def _proxyAll(
    commands: list[Command]
) -> list[Command]:
    if not isinstance(commands, list):
        raise TypeError(f"Expected a list of commands, got {commands!r}")
    
    return [_proxy(command) for command in commands]

def _proxyMap(
    commands: dict[Hashable, Command]
) -> dict[Hashable, Command]:
    if not isinstance(commands, dict):
        raise TypeError(f"Expected a dict of commands, got {commands!r}")
    
    proxiedCommands: dict[Hashable, Command] = {}
    for key, command in commands.items():
        proxiedCommands[key] = _proxy(command)
    return proxiedCommands
