"""Motion-limited evidence buffer. Persistent disagreement can request exit only.

Velocity, scan times, actuator and braking rules are unchanged. A history for estimating
a systematic fault is never used as a replacement for a current localization receipt.
"""
from collections import deque
import math
from integrity import DirectionCheck

class TravelBuffer(deque):
    """Retain up to 1 m of predicted scanner travel, with a 15 s memory cap.

    Keep at least the latest four seconds when available. Every gap in the original check
    still clears the entire buffer. At rest the span requirement is unchanged.
    """
    def __init__(self,minimum):
        super().__init__(maxlen=151)
        self.minimum=minimum
        self.length=0.

    def clear(self):
        super().clear()
        self.length=0.

    def append(self,item):
        if len(self)==self.maxlen:self._discard()
        if self:self.length+=math.dist(self[-1][:2],item[:2])
        super().append(item)
        while len(self)>self.minimum and self.length>1.:
            self._discard()

    def _discard(self):
        first=self.popleft()
        self.length=max(0.,self.length-math.dist(first[:2],self[0][:2])) if self else 0.

class TravelCheck(DirectionCheck):
    def __init__(self,rot,arm):
        super().__init__(rot,arm)
        self.trajectory=TravelBuffer(self.p.maximum)

def replay(log,rot,arm):
    observer=TravelCheck(rot,arm)
    for i,row in enumerate(log):
        if row[12]>=0 and observer.step(log,i):break
    return observer
