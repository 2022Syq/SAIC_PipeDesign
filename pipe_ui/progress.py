"""Forward measured CAD milestones to the current workbench job, if any."""
from contextvars import ContextVar


job_reporter = ContextVar("workbench_job_reporter", default=None)


def report(message, percent, completed=None, total=None, unit=""):
    callback = job_reporter.get()
    if callback:
        callback(message, percent, completed, total, unit)
