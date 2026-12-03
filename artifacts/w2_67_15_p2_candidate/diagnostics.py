"""P2 candidate diagnostics: one error type, JSON-ready issue documents.

Upstream layers raise ``region_geometry.RegionError``; this candidate wraps
them into :class:`PlanError` at the boundary so callers only ever see one
error type, with the upstream code/field/message preserved verbatim.
"""

from dataclasses import dataclass

from _upstream import region_geometry as rg


@dataclass(frozen=True)
class Issue:
    """A reportable finding.  ``retryable`` is always False offline: the caller
    re-plans, nothing here retries a live system."""

    field: str
    code: str
    message: str
    retryable: bool = False

    def as_dict(self) -> dict:
        return {"field": self.field, "code": self.code,
                "message": self.message, "retryable": self.retryable}


class PlanError(ValueError):
    """A caller error that must be reported, never silently repaired."""

    def __init__(self, code: str, message: str, field: str = "",
                 *, retryable: bool = False):
        super().__init__(f"{code} {field or '/'}: {message}")
        self.issue = Issue(field, code, message, retryable)

    def as_dict(self) -> dict:
        return self.issue.as_dict()


def wrap_upstream(error: rg.RegionError) -> PlanError:
    """Re-raise an upstream RegionError as a PlanError, fields preserved."""
    return PlanError(error.code, error.message, error.field)


def issue(code: str, message: str, field: str = "") -> dict:
    """A non-fatal finding for the result document's ``issues`` list."""
    return {"code": code, "message": message, "field": field, "retryable": False}
