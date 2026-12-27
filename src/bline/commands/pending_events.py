from collections.abc import Callable
from dataclasses import dataclass
from logging import Logger, getLogger
from typing import Final, final

from bline.following import FollowerSession
    
    
@final
class PendingEvents:
    """
    Scheduler-thread queue: dispatch occurs outside the path coroutine,
    so events have independent lifetimes.
    
    All comments in this file are for my understanding;
    they were not included in the source code.
    """
    
    _logger: Final[Logger] = getLogger(__name__)
    _registry: Final[dict[str, Callable]]
    _pending: Final[list["PendingEvents.Entry"]]
    _clearGeneration: int
    
    def __init__(self) -> None:
        self._registry = {}
        self._pending = []
        self._clearGeneration = 0
    
    @final
    class Execution(FollowerSession.EventRun):
        """Pointer of sorts to the outer PendingEvents instance,
        which is used to enqueue and cancel events.
        
        Many Execution and PendingEvents instances will exist at once
        (one PendingEvent per builder, one Execution per FollowPath command built),
        but each Execution instance shares the same registry and pending queue in
        the PendingEvents instance, necessitating the cancelled bool.
        """
        
        cancelled: bool = False
        pendingEvents: "PendingEvents"
        
        # These methods call the PendingEvent equivalent methods
        def enqueue(self, key: str) -> None:
            self.pendingEvents.enqueue(self, key)
            
        def cancel(self) -> None:
            self.pendingEvents.cancel(self)
    
    def begin(self) -> FollowerSession.EventRun:
        """
        Initializes the Execution "pointer" instance to be used to cancel or
        enqueue events for this FollowPath builder.
        """

        output = PendingEvents.Execution()
        output.pendingEvents = self
        return output
    
    @dataclass(frozen=True)
    class Entry:
        owner: "PendingEvents.Execution"
        action: Callable
    
    def register(
        self,
        key: str,
        action: Callable
    ) -> None:
        """
        Registers this key and action pair for use by all FollowPath commands
        generated from this builder.

        Args:
            key: name of the event trigger
            action: callback to invoke when the event is triggered
        """
        
        if (key == None or key == "" or action == None):
            self._logger.warning("FollowPath: Ignoring invalid event trigger registration")
            return
        
        self._registry[key] = action
        
    def enqueue(
        self,
        owner: "PendingEvents.Execution",
        key: str
    ) -> None:
        """Enqueues an event for execution on the next dispatch cycle.

        Args:
            owner: Execution instance that owns this event
            key: name of the event to enqueue
        """

        action: Callable | None = self._registry.get(key, None)
        if (action == None):
            self._logger.warning("FollowPath: Unregistered event trigger key: " + key)
        elif (not owner.cancelled):
            self._pending.append(PendingEvents.Entry(owner, action))
    
    def cancel(
        self,
        owner: "PendingEvents.Execution"
    ) -> None:
        """
        Sets the cancelled flag for this Execution instance and removes
        any pending events owned by it.
        """
        
        if (owner == None): return
        owner.cancelled = True
        self._pending[:] = [entry for entry in self._pending if entry.owner != owner]
    
    def clear(self) -> None:
        """Clears all pending events and increments the generation counter."""
        self._pending.clear()
        self._clearGeneration += 1
        
    def dispatch(self) -> None:
        """Invokes all pending events, unless cancelled or cleared."""
        
        # Snapshot the batch: callbacks may enqueue more events, which belong to the next poll.
        generation = self._clearGeneration
        batch = self._pending.copy()
        self._pending.clear()
        
        for entry in batch:
            # A cleanup action may clear events during this poll, including this detached batch.
            if (generation != self._clearGeneration): break
            if (entry.owner.cancelled): continue
            try:
                entry.action()
            except Exception as e:  # noqa: BLE001
                self._logger.warning("FollowPath: Event trigger callback failed: " + str(e))
