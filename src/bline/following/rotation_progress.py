from dataclasses import dataclass
from typing import Final, final

import wpimath
from wpimath.geometry import Pose2d, Rotation2d, Translation2d

from bline._utils import clamp
from bline.path import PathElement, RotationTarget, TranslationTarget


@final
class RotationProgress:
    """
    Keeps the requested heading continuous when translation hands off early.
    At a cut corner, the remaining interpolation starts from the heading requested at
    the same robot position on the old segment. PID and slew limits control actual motion.
    Progress is measured along the path in metres; headings are unwrapped radians.
    """
    
    _EPSILON: Final[float] = 1e-9
    
    @dataclass(frozen=True)
    class _Segment:
        targetIndex: int
        start: Translation2d
        end: Translation2d
        startS: float
        length: float
        
        def ratio(self, point: Translation2d) -> float:
            if self.length < RotationProgress._EPSILON:
                return 1.0
            delta: Translation2d = point - self.start
            direction: Translation2d = self.end - self.start
            return clamp(delta.dot(direction) / (self.length * self.length), 0.0, 1.0)

        def project(self, point: Translation2d) -> float:
            return self.startS + self.length * self.ratio(point)
        
        def distance(self, point: Translation2d) -> float:
            return(
                self.start + (self.end - self.start) * self.ratio(point)
            ).distance(point)
        
        def along(self, movement: Translation2d) -> float:
            direction: Translation2d = self.end - self.start
            return direction.dot(movement)
    
    @dataclass(frozen=True)
    class _Frame:
        elementIndex: int
        s: float
        theta: float
        interpolate: bool
    
    @dataclass(frozen=True)
    class _Join:
        s: float
        theta: float
        endS: float
        endTheta: float
    
    @dataclass(frozen=True)
    class Sample:
        headingRadians: float
        activeIndex: int
        previousIndex: int
        intervalProgress: float
    
    _segments: Final[list[_Segment]]
    _frames: Final[list[_Frame]]
    _initialHeading: Final[float]
    _previousPosition: Translation2d
    _segmentIndex: int
    _acceptedS: float
    _join: _Join | None
    _tailHeading: float | None
    
    def __init__(
        self,
        elements: list[PathElement],
        startPose: Pose2d
    ) -> None:
        # Extra code because _segments and _frames are mutable
        self._segments = []
        self._frames = []
        
        self._initialHeading = startPose.rotation().radians()
        self._previousPosition = startPose.translation()
        self._segmentIndex = 0
        self._acceptedS = 0.0
        self._join = None
        self._tailHeading = None
        previous: Translation2d = self._previousPosition
        s: float = 0.0
        for i, target in enumerate(elements):
            if not isinstance(target, TranslationTarget): continue
            
            length: float = previous.distance(target.translation)
            self._segments.append(self._Segment(
                i,
                previous,
                target.translation,
                s,
                length
            ))
            s += length
            previous = target.translation
        
        for i, rotation in enumerate(elements):
            if not isinstance(rotation, RotationTarget): continue
            
            owning: RotationProgress._Segment | None = None
            for segment in self._segments:
                if segment.targetIndex > i:
                    owning = segment
                    break
            
            if owning is not None:
                self._frames.append(self._Frame(
                    i,
                    owning.startS + clamp(rotation.tRatio, 0.0, 1.0) * owning.length,
                    rotation.rotation.radians(),
                    rotation.profiledRotation
                ))
        
        # Equal-distance authored targets deliberately 
        # resolve to the last target in the path order.
        self._frames.sort(key=lambda frame: frame.s)
        unwrapped: float = self._initialHeading
        for i, frame in enumerate(self._frames):
            unwrapped += wpimath.angleModulus(frame.theta - unwrapped)
            self._frames[i] = self._Frame(
                frame.elementIndex,
                frame.s,
                unwrapped,
                frame.interpolate
            )
    
    def update(
        self,
        position: Translation2d,
        authorizedTranslationIndex: int
    ) -> Sample:
        if not self._segments:
            return self.Sample(
                self._initialHeading,
                -1,
                -1,
                0
            )
        
        while (
            self._segmentIndex + 1 < len(self._segments)
            and self._segments[self._segmentIndex].length < self._EPSILON
            and self._segments[self._segmentIndex + 1].targetIndex 
            <= authorizedTranslationIndex
        ):
            self._segmentIndex += 1
        
        oldSegment: RotationProgress._Segment = self._segments[self._segmentIndex]
        oldS: float = max(self._acceptedS, oldSegment.project(position))
        oldHeading: float = self._heading(oldS)
        movement: Translation2d = position - self._previousPosition
        switched: bool = False
        while self._segmentIndex + 1 < len(self._segments):
            current: RotationProgress._Segment
            next: RotationProgress._Segment
            current, next = self._segments[self._segmentIndex : self._segmentIndex + 2]
            if next.targetIndex > authorizedTranslationIndex:
                break
            
            # Coincident/retraced legs need traversal and motion direction to break distance ties.
            retracing: bool = (
                abs(current.distance(position) - next.distance(position)) <= self._EPSILON
                and current.along(movement) < - self._EPSILON
                and next.along(movement) > self._EPSILON
            )
            if (
                current.length < self._EPSILON 
                or current.ratio(position) >= 1.0 - self._EPSILON
                or next.distance(position) + self._EPSILON < current.distance(position)
                or retracing
            ):
                self._segmentIndex += 1
                switched = True
            else:
                break
        
        self._acceptedS = max(oldS, self._segments[self._segmentIndex].project(position))
        if switched and self._acceptedS > oldS + self._EPSILON:
            future: RotationProgress._Frame | None = self._nextFrame(self._acceptedS)
            # Direct-heading targets intentionally remain immediate, as in existing files.
            if (
                future is not None 
                and future.interpolate 
                and abs(self._heading(self._acceptedS) - oldHeading) 
                > self._EPSILON
            ):
                self._join = self._Join(
                    self._acceptedS,
                    oldHeading,
                    future.s,
                    future.theta
                )
                self._tailHeading = None
            
            elif (
                future is None
                and abs(self._heading(self._acceptedS) - oldHeading)
                > self._EPSILON
            ):
                segment: RotationProgress._Segment = (
                    self._segments[self._segmentIndex]
                )
                endS: float = segment.startS + segment.length
                if endS > self._acceptedS + self._EPSILON:
                    self._join = self._Join(
                        self._acceptedS,
                        oldHeading,
                        endS,
                        self.finalHeadingRadians()
                    )
                    self._tailHeading = None
                else:
                    self._tailHeading = oldHeading
        
        self._previousPosition = position
        # Python scope does not allow 2 next variables,
        # so this "next" has been renamed to nextFrame
        nextFrame: RotationProgress._Frame | None = self._nextFrame(self._acceptedS)
        previous: RotationProgress._Frame | None = self._previousFrame(self._acceptedS)
        startS: float = 0 if previous is None else previous.s
        ratio: float = 1 if nextFrame is None else clamp(
            (self._acceptedS - startS)
            / max(self._EPSILON, nextFrame.s - startS),
            0.0,
            1.0
        )
        
        
        return self.Sample(
            self._heading(self._acceptedS),
            -1 if nextFrame is None else nextFrame.elementIndex,
            -1 if previous is None else previous.elementIndex,
            ratio
        )
    
    def finalHeadingRadians(self) -> float:
        return(
            self._initialHeading
            if not self._frames
            else self._frames[-1].theta
        )
    
    def finalElementIndex(self) -> int:
        return(
            -1
            if not self._frames
            else self._frames[-1].elementIndex
        )
    
    def targetPose(self, elementIndex: int) -> Pose2d:
        for frame in self._frames:
            if frame.elementIndex != elementIndex:
                continue
            
            for segment in self._segments:
                if segment.startS + segment.length + self._EPSILON < frame.s:
                    continue
                
                ratio: float = (
                    1.0
                    if segment.length < self._EPSILON
                    else clamp((frame.s - segment.startS) / segment.length, 0.0, 1.0)
                )
                return Pose2d(
                    segment.start + (segment.end - segment.start) * ratio,
                    Rotation2d(frame.theta)
                )
        
        raise ValueError(f"Unknown rotation element {elementIndex}")
    
    def _nextFrame(self, s: float) -> _Frame | None:
        for frame in self._frames:
            if frame.s > s + self._EPSILON:
                return frame
        return None
    
    def _previousFrame(self, s: float) -> _Frame | None:
        previous: RotationProgress._Frame | None = None
        for frame in self._frames:
            if frame.s > s + self._EPSILON:
                break
            previous = frame
        return previous
    
    def _heading(self, s: float) -> float:
        next: RotationProgress._Frame | None = self._nextFrame(s)
        if next is not None and not next.interpolate:
            return next.theta
        if self._join is not None and s >= self._join.s and s < self._join.endS:
            return(
                self._join.theta
                + (s - self._join.s)
                / (self._join.endS - self._join.s)
                * (self._join.endTheta - self._join.theta)
            )
        if not next:
            return(
                self.finalHeadingRadians()
                if not self._tailHeading
                else self._tailHeading
            )
        
        previous: RotationProgress._Frame | None = self._previousFrame(s)
        startS: float = 0 if previous is None else previous.s
        startHeading: float = (
            self._initialHeading 
            if previous is None 
            else previous.theta
        )
        return(
            startHeading
            + clamp((s - startS) / (next.s - startS), 0.0, 1.0)
            * (next.theta - startHeading)
        )
