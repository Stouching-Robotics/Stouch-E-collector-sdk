"""Track a static PCB patch below the lamp, independently of its RGB sequence."""
from __future__ import annotations

import numpy as np


class TrackingLost(ValueError):
    pass


class RoiTracker:
    def __init__(self, roi: tuple[int, int, int, int]):
        import cv2
        self.cv = cv2
        self.initial = tuple(roi)
        x, y, self.width, self.height = roi
        self.centre = np.array([x+self.width/2, y+self.height/2], dtype=float)
        self.template = None
        self.scale = None
        self.anchor = None
        self.initial_anchor = None
        self.frames = 0
        self.minimum_correlation = 1.0
        self.positions: list[tuple[int, int, int, int]] = []

    def update(self, rgb):
        cv = self.cv
        left_eye = rgb[:, :rgb.shape[1] // 2]
        if self.scale is None:
            self.scale = min(1.0, 800 / left_eye.shape[1])
        small = cv.resize(left_eye, None, fx=self.scale, fy=self.scale,
                          interpolation=cv.INTER_AREA)
        gray = cv.cvtColor(small, cv.COLOR_RGB2GRAY)
        if self.template is None:
            # The label and board below the lamp. The nearest edge stays
            # 24 pixels below the ROI, excluding the RGB dies and their halo.
            x, y = self.centre * self.scale
            left = max(0, int(x-48*self.scale))
            right = min(gray.shape[1], int(x+80*self.scale))
            top = int((self.initial[1]+self.height+24)*self.scale)
            bottom = min(gray.shape[0], int((self.initial[1]+self.height+104)*self.scale))
            self.template = gray[top:bottom, left:right].copy()
            if self.template.size == 0 or self.template.std() < 2:
                raise TrackingLost("initial PCB patch has insufficient texture")
            self.anchor = np.array([left, top], dtype=float)
            self.initial_anchor = self.anchor.copy()
        else:
            th, tw = self.template.shape
            margin = max(4, int(20*self.scale))
            left = max(0, int(self.anchor[0])-margin)
            top = max(0, int(self.anchor[1])-margin)
            right = min(gray.shape[1], int(self.anchor[0])+tw+margin+1)
            bottom = min(gray.shape[0], int(self.anchor[1])+th+margin+1)
            scores = cv.matchTemplate(gray[top:bottom,left:right], self.template,
                                      cv.TM_CCOEFF_NORMED)
            _, score, _, location = cv.minMaxLoc(scores)
            if score < 0.6:
                raise TrackingLost(f"frame {self.frames}: PCB template correlation {score:.3f} < 0.6")
            self.minimum_correlation = min(self.minimum_correlation, score)
            self.anchor = np.array([left+location[0], top+location[1]], dtype=float)
        self.frames += 1
        shift = (self.anchor-self.initial_anchor)/self.scale
        x = int(round(self.initial[0]+shift[0]))
        y = int(round(self.initial[1]+shift[1]))
        if x < 0 or y < 0 or x+self.width > left_eye.shape[1] or y+self.height > left_eye.shape[0]:
            raise TrackingLost(f"frame {self.frames}: lamp moved outside the left image")
        roi = (x, y, self.width, self.height)
        self.positions.append(roi)
        return roi

    def summary(self):
        xy = np.array(self.positions)[:, :2]
        return {"method": "fixed PCB texture template below lamp; normalised correlation",
                "frames": self.frames, "initial_roi": list(self.initial),
                "last_roi": list(self.positions[-1]),
                "minimum_correlation": self.minimum_correlation,
                "x_range": [int(xy[:,0].min()), int(xy[:,0].max())],
                "y_range": [int(xy[:,1].min()), int(xy[:,1].max())]}
