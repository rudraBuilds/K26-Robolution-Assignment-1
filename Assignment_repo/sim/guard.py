"""Runs student code safely so a missing/buggy function never kills the demo.
PROVIDED to students - do not edit."""
import traceback


class Guard:
    def __init__(self, strict=False, log=print):
        self.strict, self.log = strict, log
        self.missing = []          # labels of functions that raised NotImplementedError
        self.errors = {}           # label -> last error message (functions that crashed)

    def run(self, label, fn, fallback=None, *args, **kw):
        """Call fn(*args); on NotImplementedError / crash return `fallback`."""
        if label in self.missing:
            return fallback
        try:
            return fn(*args, **kw)
        except NotImplementedError:
            if self.strict:
                raise
            self.missing.append(label)
            self.log(f"[TODO ] '{label}' is not implemented yet -> skipping it")
            return fallback
        except Exception as e:
            if self.strict:
                raise
            if label not in self.errors:
                tb = traceback.extract_tb(e.__traceback__)[-1]
                self.log(f"[ERROR] '{label}' crashed: {type(e).__name__}: {e}  "
                         f"(student.py line {tb.lineno})  -> using a fallback")
            self.errors[label] = f"{type(e).__name__}: {e}"
            return fallback

    def summary(self):
        parts = []
        if self.missing:
            parts.append("not implemented: " + ", ".join(self.missing))
        if self.errors:
            parts.append("crashed: " + ", ".join(self.errors))
        return "; ".join(parts)
