from collections.abc import Callable, Hashable

import commands2
import pytest
from commands2 import Command, CommandScheduler, Subsystem, cmd

from bline.commands import BLineCommandsV2


class SubsystemTest(Subsystem):
    pass

class EventSchedulingCommand(Command):
    def __init__(
        self,
        drive_subsystem: Subsystem,
        event_command: Command,
        state: dict[str, bool],
    ) -> None:
        super().__init__()
        self._event_command = event_command
        self._state = state
        self._event_scheduled = False
        self.add_requirements(drive_subsystem)

    def execute(self) -> None:
        if not self._event_scheduled:
            CommandScheduler.get_instance().schedule(self._event_command)
            self._event_scheduled = True

    def is_finished(self) -> bool:
        return self._event_scheduled and self._state["event_ran"]

    def runs_when_disabled(self) -> bool:
        return True

@pytest.fixture
def scheduler():
    sched = CommandScheduler.get_instance()
    sched.cancel_all()
    sched.clear_composed_commands()
    sched.enable()
    yield sched
    sched.cancel_all()
    sched.clear_composed_commands()
    sched.enable()

def requiring_command(subsystem: Subsystem) -> Command:
    return cmd.run(lambda: None, subsystem).ignoring_disable(True)


def runOnceDisabled(action: Callable[[], None], *requirements: Subsystem) -> Command:
    return cmd.run_once(action, *requirements).ignoring_disable(True)


def runSchedulerUntil(
    scheduler: CommandScheduler, condition: Callable[[], bool], max_cycles: int
) -> None:
    for _ in range(max_cycles):
        if condition():
            break
        scheduler.run()


def runSchedulerCycles(scheduler: CommandScheduler, cycles: int) -> None:
    for _ in range(cycles):
        scheduler.run()

def testSequenceDoesNotInheritChildRequirements():
    subsystem = SubsystemTest()
    command = BLineCommandsV2.sequence(requiring_command(subsystem))
    assert (
        len(command.get_requirements()) == 0
    ), "Sequence should only see proxy requirements"

def testRepeatingSequenceDoesNotInheritChildRequirements():
    subsystem = SubsystemTest()
    command = BLineCommandsV2.repeating_sequence(requiring_command(subsystem))
    assert (
        len(command.get_requirements()) == 0
    ), "Repeating sequence should only see proxy requirements"

def testParallelDoesNotInheritChildRequirements():
    subsystem = SubsystemTest()
    command = BLineCommandsV2.parallel(requiring_command(subsystem))
    assert (
        len(command.get_requirements()) == 0
    ), "Parallel should only see proxy requirements"

def testParallelAcceptsChildrenWithSameRequirement():
    subsystem = SubsystemTest()
    command = BLineCommandsV2.parallel(
        requiring_command(subsystem), requiring_command(subsystem)
    )
    assert (
        len(command.get_requirements()) == 0
    ), "Parallel should only see proxy requirements"

def testRaceDoesNotInheritChildRequirements():
    subsystem = SubsystemTest()
    command = BLineCommandsV2.race(requiring_command(subsystem))
    assert (
        len(command.get_requirements()) == 0
    ), "Race should only see proxy requirements"

def testDeadlineDoesNotInheritChildRequirements():
    subsystem = SubsystemTest()
    command = BLineCommandsV2.deadline(
        requiring_command(subsystem),
        requiring_command(subsystem)
    )
    assert (
        len(command.get_requirements()) == 0
    ), "Deadline should only see proxy requirements"

def testEitherDoesNotInheritChildRequirements():
    subsystem = SubsystemTest()
    command = BLineCommandsV2.either(
        requiring_command(subsystem),
        requiring_command(subsystem),
        lambda: True
    )
    assert (
        len(command.get_requirements()) == 0
    ), "Conditional command should only see proxy requirements"

def testSelectDoesNotInheritChildRequirements():
    aSubsystem = SubsystemTest()
    bSubsystem = SubsystemTest()
    commands: dict[Hashable, Command] = {
        "a": requiring_command(aSubsystem),
        "b": requiring_command(bSubsystem)
    }
    command = BLineCommandsV2.select(
        commands,
        lambda: "a"
    )
    assert (
        len(command.get_requirements()) == 0
    ), "Select command should only see proxy requirements"

def testDeferKeepsExplicitRequirementsAndDoesNotInheritSuppliedCommandRequirements():
    explicitSubsystem = SubsystemTest()
    suppliedSubsystem = SubsystemTest()
    command = BLineCommandsV2.defer(
        lambda: requiring_command(suppliedSubsystem),
        explicitSubsystem
    )
    assert (
        {explicitSubsystem} == command.get_requirements()
    ), "Defer should keep explicit requirements"
    assert (
        command.get_requirements() != suppliedSubsystem
    ), "Defer should not inherit supplied command requirements"

def testDeferredProxyDoesNotDeclareRequirements():
    subsystem = SubsystemTest()
    command = BLineCommandsV2.deferredProxy(
        lambda: requiring_command(subsystem)
    )
    assert (
        len(command.get_requirements()) == 0
    ), "Deferred proxy should not declare supplied requirements"

def testRawSequenceIsInterruptedByEventCommandRequirementConflict(scheduler):
    sharedSubsystem = SubsystemTest()
    driveSubsystem = SubsystemTest()
    eventRanState = {"event_ran": False, "post_ran": False}
    
    eventCommand = runOnceDisabled(
        lambda: eventRanState.update({"event_ran": True}),
        sharedSubsystem
    )
    pathCommand = EventSchedulingCommand(
        driveSubsystem,
        eventCommand,
        eventRanState
    )
    
    auto = commands2.cmd.sequence(
        runOnceDisabled(lambda: None, sharedSubsystem),
        pathCommand,
        runOnceDisabled(lambda: eventRanState.update({"post_ran": True}), sharedSubsystem)
    )
    
    scheduler.schedule(auto)
    runSchedulerUntil(scheduler, lambda: eventRanState["event_ran"], 10)
    runSchedulerCycles(scheduler, 5)
    
    assert (
        eventRanState["event_ran"]
    ), "Event command should run after interrupting the raw sequence"
    assert (
        not eventRanState["post_ran"]
    ), "Raw sequence should be canceled before the post-path command"
    assert (
        not scheduler.is_scheduled(auto)
    ), "Raw sequence should no longer be scheduled"

def testBLineSequenceAllowsEventCommandToUseSubsystemFromEarlierAndLaterChildren(scheduler):
    sharedSubsystem = SubsystemTest()
    driveSubsystem = SubsystemTest()
    eventRanState = {"event_ran": False, "post_ran": False}
    
    eventCommand = runOnceDisabled(
        lambda: eventRanState.update({"event_ran": True}),
        sharedSubsystem
    )
    pathCommand = EventSchedulingCommand(
        driveSubsystem,
        eventCommand,
        eventRanState
    )
    
    auto = BLineCommandsV2.sequence(
        runOnceDisabled(lambda: None, sharedSubsystem),
        pathCommand,
        runOnceDisabled(lambda: eventRanState.update({"post_ran": True}), sharedSubsystem)
    )
    
    scheduler.schedule(auto)
    runSchedulerUntil(scheduler, lambda: eventRanState["event_ran"], 20)
    runSchedulerCycles(scheduler, 3)
    
    assert (
        eventRanState["event_ran"]
    ), "Event command should run after interrupting the raw sequence"
    assert (
        eventRanState["post_ran"]
    ), "Raw sequence should be canceled before the post-path command"
    assert (
        scheduler.is_scheduled(auto)
    ), "Raw sequence should no longer be scheduled"

def testEitherRunsSelectedProxiedBranch(scheduler):
    subsystem = SubsystemTest()
    eventRanState = {"event_ran": False}
    
    command = BLineCommandsV2.either(
        runOnceDisabled(
            lambda: eventRanState.update({"event_ran": True}),
            subsystem
        ),
        commands2.cmd.none(),
        lambda: True
    )

    scheduler.schedule(command)
    runSchedulerUntil(scheduler, lambda: eventRanState["event_ran"], 10)
    
    assert (
        eventRanState["event_ran"]
    ), "Selected true branch should run through its proxy"

def testSelectRunsSelectedProxiedBranch(scheduler):
    subsystem = SubsystemTest()
    eventRanState = {"event_ran": False}
    commands: dict[Hashable, Command] = {
        "selected": runOnceDisabled(
            lambda: eventRanState.update({"event_ran": True}),
            subsystem
        ),
        "other": commands2.cmd.none()
    }

    command = BLineCommandsV2.select(
        commands,
        lambda: "selected"
    )

    scheduler.schedule(command)
    runSchedulerUntil(scheduler, lambda: eventRanState["event_ran"], 10)

    assert (
        eventRanState["event_ran"]
    ), "Selected map branch should run through its proxy"

def testDeferRunsSuppliedProxiedCommand(scheduler):
    subsystem = SubsystemTest()
    eventRanState = {"event_ran": False}
    
    command = BLineCommandsV2.defer(
        lambda: runOnceDisabled(
            lambda: eventRanState.update({"event_ran": True}),
            subsystem
        ),   
    )
    
    scheduler.schedule(command.ignoring_disable(True))
    runSchedulerUntil(scheduler, lambda: eventRanState["event_ran"], 10)
    
    assert (
        eventRanState["event_ran"]
    ), "Deferred supplied command should run through its proxy"
    
def testDeferredProxyRunsSuppliedCommand(scheduler):
    subsystem = SubsystemTest()
    eventRanState = {"event_ran": False}
    
    command = BLineCommandsV2.deferredProxy(
        lambda: runOnceDisabled(
            lambda: eventRanState.update({"event_ran": True}),
            subsystem
        )
    )
    
    scheduler.schedule(command.ignoring_disable(True))
    runSchedulerUntil(scheduler, lambda: eventRanState["event_ran"], 10)
    
    assert (
        eventRanState["event_ran"]
    ), "Deferred proxy should run supplied command"
