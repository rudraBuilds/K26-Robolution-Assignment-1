"""Live "what the robot sees" window (OpenCV) showing each stage of the vision
pipeline.  PROVIDED to students - do not edit."""
import numpy as np

TITLE = "Robot camera feed  (press any key in this window - or just close PyBullet - to quit)"


def _label(cv2, panel, text, color=(0, 255, 255)):
    cv2.rectangle(panel, (0, 0), (panel.shape[1], 18), (0, 0, 0), -1)
    cv2.putText(panel, text, (4, 13), cv2.FONT_HERSHEY_SIMPLEX, 0.45, color, 1, cv2.LINE_AA)


def _panel(cv2, image, title, todo, size):
    """Build one labelled BGR panel from a gray/BGR image, or a TODO notice if image is None."""
    h, w = size
    if image is None:
        p = np.zeros((h, w, 3), np.uint8)
        cv2.putText(p, "waiting for:", (10, h // 2 - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 140, 255), 1, cv2.LINE_AA)
        cv2.putText(p, todo or "?", (10, h // 2 + 14), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 140, 255), 1, cv2.LINE_AA)
    else:
        p = np.asarray(image)
        if p.ndim == 2:
            p = cv2.cvtColor(p.astype(np.uint8), cv2.COLOR_GRAY2BGR)
        p = np.ascontiguousarray(p.astype(np.uint8))
    _label(cv2, p, title)
    return p


class Feed:
    def __init__(self, enabled, log=print):
        self.on, self.log = bool(enabled), log
        self.last = None
        if self.on:
            try:
                import cv2
                cv2.namedWindow(TITLE, cv2.WINDOW_AUTOSIZE)
                cv2.moveWindow(TITLE, 0, 40)
            except Exception as e:
                self.log(f"[feed] OpenCV window unavailable ({type(e).__name__}); "
                         "install 'opencv-python' (not -headless) to see it. Use output/*.png instead.")
                self.on = False

    def update(self, img_rgb, blurred, edges, segs, missing):
        """Draw/refresh the 2x2 feed. `None` for a stage means 'not available yet'."""
        if not self.on:
            return
        try:
            import cv2
            h, w = img_rgb.shape[:2]
            cam = cv2.cvtColor(img_rgb, cv2.COLOR_RGB2BGR)
            ov = cam.copy()
            for (x1, y1, x2, y2) in segs or []:
                cv2.line(ov, (int(x1), int(y1)), (int(x2), int(y2)), (0, 255, 0), 2)
            miss = lambda *names: next((n for n in names if n in missing), names[-1])
            panels = [
                _panel(cv2, cam, "1. camera", "", (h, w)),
                _panel(cv2, blurred, "2. gray + blur", miss("to_grayscale", "gaussian_blur"), (h, w)),
                _panel(cv2, edges, "3. edges after ROI", miss("detect_edges", "region_of_interest"), (h, w)),
                _panel(cv2, ov if segs is not None else None,
                       f"4. line segments: {len(segs or [])}", miss("detect_line_segments"), (h, w)),
            ]
            grid = np.vstack([np.hstack(panels[:2]), np.hstack(panels[2:])])
            self.last = grid
            cv2.imshow(TITLE, grid)
            cv2.waitKey(1)
        except Exception as e:
            self.log(f"[feed] feed window disabled: {type(e).__name__}: {e}")
            self.on = False

    def pump(self):
        """Keep the window responsive while idle."""
        if self.on:
            try:
                import cv2
                cv2.waitKey(1)
            except Exception:
                self.on = False

    def close(self):
        if self.on:
            try:
                import cv2
                cv2.destroyAllWindows()
                cv2.waitKey(1)
            except Exception:
                pass
