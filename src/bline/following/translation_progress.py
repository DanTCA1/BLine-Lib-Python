from dataclasses import dataclass
from typing import Final, cast, final

from wpimath.geometry import Pose2d, Translation2d

from bline._utils import clamp
from bline.path import (
    EventTrigger,
    HandoffMode,
    PathElement,
    PreparedPath,
    TranslationTarget,
)


@final
class TranslationProgress:
    """Tracks ordered translation targets and projects the robot onto their incoming segments."""
    
    _SEGMENT_LENGTH_EPSILON_METERS: Final[float] = 1e-6
    # Retains the existing projection fallback for segments shorter than 1 mm.
    _PROJECTION_LENGTH_SQUARED_EPSILON: Final[float] = 1e-6
    
    @dataclass(frozen=True)
    class Segment:
        startTranslation: Translation2d
        endTranslation: Translation2d
        segmentLength: float
        segmentProgress: float
        
        def isDegenerate(self) -> bool:
            return(
                self.segmentLength
                < TranslationProgress._SEGMENT_LENGTH_EPSILON_METERS
            )
    
    @dataclass(frozen=True)
    class CrossTrack:
        closestPoint: Translation2d
        errorMeters: float
        leftNormal: Translation2d
    
    _elements: Final[list[tuple[
        PathElement,
        PreparedPath.MotionConstraint | None
    ]]]
    _origin: Final[Translation2d]
    _index: int
    
    def __init__(
        self,
        elements: list[tuple[PathElement, PreparedPath.MotionConstraint | None]],
        start: Pose2d
    ) -> None:
        self._elements = elements
        self._origin = start.translation()
        self._index = self._next(0)
    
    def index(self) -> int:
        return self._index
    def isLast(self) -> bool:
        return self._next(self._index + 1) < 0
    def target(self) -> Translation2d:
        return self._translation(self._index)
    
    def advance(self, pose: Pose2d) -> None:
        while (not self.isLast()):
            target: TranslationTarget = cast(TranslationTarget, self._elements[self._index][0])
            segment: TranslationProgress.Segment = self.segment(pose)
            distance: float = pose.translation().distance(target.translation)
            handoff: float | None = target.intermediateHandoffRadiusMeters
            
            if handoff is None:
                raise ValueError("Intermediate handoff radius was None for a TranslationTarget")
            
            threshold: float = (
                0 
                if segment.isDegenerate() 
                else clamp(1 - handoff / segment.segmentLength, 0.0, 1.0)
            )
            if target.handoffMode is None:
                raise ValueError("Handoff mode was None for a TranslationTarget")
            reached: bool = (
                segment.isDegenerate()
                or distance <= handoff
                or (
                    target.handoffMode == HandoffMode.PROGRESS
                    and segment.segmentProgress >= threshold
                )
            )
            if not reached:
                return
            self._index = self._next(self._index + 1)
    
    def segment(self, pose: Pose2d) -> Segment:
        start: Translation2d = self._translation(self._previous(self._index - 1))
        end: Translation2d = self.target()
        length: float = start.distance(end)
        return self.Segment(
            start,
            end,
            length,
            (
                1
                if length < self._SEGMENT_LENGTH_EPSILON_METERS
                else self._project(start, end, pose.translation())
            )
        )
    
    def remainingDistance(self, pose: Pose2d) -> float:
        previous: Translation2d = pose.translation()
        remaining: float = 0.0
        i: int = self._index
        while i >= 0:
            target: Translation2d = self._translation(i)
            remaining += previous.distance(target)
            previous = target
            i = self._next(i + 1)
        
        return remaining

    def crossTrack(self, pose: Pose2d) -> CrossTrack:
        """
        Measures sideways distance to the active segment's line. 
        Positive error is on its left.
        """
        
        start: Translation2d = self._translation(self._previous(self._index - 1))
        delta: Translation2d = self.target() - start
        length: float = delta.norm()
        if length < self._SEGMENT_LENGTH_EPSILON_METERS:
            return self.CrossTrack(start, 0.0, Translation2d())
        
        normal: Translation2d = Translation2d(-delta.y, delta.x) / length
        offset: Translation2d = pose.translation() - start
        error: float = offset.dot(normal)
        # Do not clamp this project: distance behind an endpoint is not lateral error.
        closest: Translation2d = pose.translation() - normal * error
        return self.CrossTrack(closest, error, normal)
    
    def eventReached(self, eventIndex: int, pose: Pose2d) -> bool:
        if eventIndex > self._index:
            return False
        
        endIndex: int = self._next(eventIndex + 1)
        
        if endIndex < self._index:
            return True
        if endIndex < 0:
            return False
        
        start: Translation2d = self._translation(self._previous(eventIndex - 1))
        end: Translation2d = self._translation(endIndex)
        if start.distance(end) < self._SEGMENT_LENGTH_EPSILON_METERS:
            return True
        
        event: EventTrigger = cast(EventTrigger, self._elements[eventIndex][0])
        
        return self._project(start, end, pose.translation()) >= event.tRatio
    
    def _next(self, start: int) -> int:
        for i in range(max(0, start), len(self._elements)):
            if isinstance(self._elements[i][0], TranslationTarget):
                return i
        return -1
    
    def _previous(self, start: int) -> int:
        for i in range(start, -1, -1):
            if isinstance(self._elements[i][0], TranslationTarget):
                return i
        return -1
    
    def _translation(self, index: int) -> Translation2d:
        return(
            self._origin
            if index < 0
            else cast(TranslationTarget, self._elements[index][0]).translation
        )
    
    @classmethod
    def _project(
        cls,
        start: Translation2d,
        end: Translation2d,
        point: Translation2d
    ) -> float:
        dx: float = end.x - start.x
        dy: float = end.y - start.y
        lengthSquared: float = dx**2 + dy**2
        if lengthSquared < cls._PROJECTION_LENGTH_SQUARED_EPSILON:
            return 0.0
        
        return clamp(
            ((point.x - start.x) * dx
            + (point.y - start.y) * dy) / lengthSquared,
            0,
            1
        )
    