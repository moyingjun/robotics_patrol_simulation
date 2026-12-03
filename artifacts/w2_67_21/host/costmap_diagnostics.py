"""Pure-stdlib diagnostics for the costmap unfreeze service probe.

This module is the executable checkpoint for the W2.67-21 costmap
diagnostics work.  It intentionally has no ROS, rclpy, Gazebo or Nav2
dependency: the caller supplies the discovery and request callables and the
lead integration keeps the rclpy node and its teardown semantics.

Contract
--------
``probe_unfreeze(service_name, discover, request, *, clock=time.monotonic)``

``discover(timeout_s)``
    Returns ``True`` only when the service was discovered within
    ``timeout_s`` seconds, otherwise ``False``.

``request(timeout_s)``
    Performs a single service request.  Returns ``None`` when no response
    arrived within ``timeout_s`` seconds, otherwise a Trigger-like response
    object exposing ``success: bool`` and ``message: str``.

Budgets are fixed at 5.0 s for discovery and 10.0 s for the response, with a
single attempt each.  A request is never issued when discovery failed.

Acceptance is unchanged: a probe is successful only when the response has
``success is True`` and ``message == 'unfrozen'``.  No retries are performed
and the gate is not weakened.

Return value
------------
``{'ok': bool,
   'detail': dict | None,
   'diagnostic': {'service': str,
                  'outcome': str,
                  'discovered': bool | None,
                  'responded': bool | None,
                  'discovery_ms': number | None,
                  'response_ms': number | None}}``

``outcome`` is one of ``SUCCESS``, ``DISCOVERY_TIMEOUT``, ``RESPONSE_TIMEOUT``,
``DENIED``, ``DISCOVERY_ERROR`` or ``RESPONSE_ERROR``.  An invalid response
shape (missing/non-``bool`` ``success`` or missing/non-``str`` ``message``)
is reported as ``RESPONSE_ERROR``.

``detail`` is ``None`` for either timeout, ``{'success': bool, 'message': str}``
for a valid response (whether accepted or denied) and ``{'error': str}`` for
discovery/response errors.

Diagnostic semantics:

* ``discovered`` is the boolean result of discovery, or ``False`` when
  discovery raised.
* ``responded`` is ``True`` when ``request`` returned a response object
  (valid or malformed), ``False`` when it returned ``None`` or raised, and
  ``None`` when no request was attempted (discovery failed).
* durations are measured with the injected monotonic ``clock`` and reported
  in milliseconds; ``response_ms`` is ``None`` when no request was attempted.

No library-load state is inferred or reported: only the observed outcome of
the supplied callables is described.
"""

import time

__all__ = [
    "probe_unfreeze",
    "DISCOVERY_TIMEOUT_S",
    "RESPONSE_TIMEOUT_S",
    "ACCEPTED_MESSAGE",
    "OUTCOME_SUCCESS",
    "OUTCOME_DISCOVERY_TIMEOUT",
    "OUTCOME_RESPONSE_TIMEOUT",
    "OUTCOME_DENIED",
    "OUTCOME_DISCOVERY_ERROR",
    "OUTCOME_RESPONSE_ERROR",
]

# Existing budgets are unchanged and must not be relaxed.
DISCOVERY_TIMEOUT_S = 5.0
RESPONSE_TIMEOUT_S = 10.0

# Exact acceptance message; unchanged from the original gate.
ACCEPTED_MESSAGE = "unfrozen"

OUTCOME_SUCCESS = "SUCCESS"
OUTCOME_DISCOVERY_TIMEOUT = "DISCOVERY_TIMEOUT"
OUTCOME_RESPONSE_TIMEOUT = "RESPONSE_TIMEOUT"
OUTCOME_DENIED = "DENIED"
OUTCOME_DISCOVERY_ERROR = "DISCOVERY_ERROR"
OUTCOME_RESPONSE_ERROR = "RESPONSE_ERROR"

_INVALID_RESPONSE = object()


def _elapsed_ms(start, clock):
    """Return the monotonic elapsed time since ``start`` in milliseconds."""
    return (clock() - start) * 1000.0


def _parse_response(response):
    """Return ``(success, message)`` for a valid response, else a sentinel."""
    try:
        success = response.success
        message = response.message
    except Exception:  # a malformed object can raise on attribute access
        return _INVALID_RESPONSE
    if not isinstance(success, bool) or not isinstance(message, str):
        return _INVALID_RESPONSE
    return success, message


def probe_unfreeze(service_name, discover, request, *, clock=time.monotonic):
    """Probe the unfreeze service once and describe the observed outcome.

    See the module docstring for the full contract.
    """
    diagnostic = {
        "service": service_name,
        "outcome": None,
        "discovered": None,
        "responded": None,
        "discovery_ms": None,
        "response_ms": None,
    }

    # --- Discovery: exactly one attempt inside the fixed 5.0 s budget. ---
    discovery_start = clock()
    try:
        discovered = bool(discover(DISCOVERY_TIMEOUT_S))
    except Exception as exc:
        diagnostic["discovery_ms"] = _elapsed_ms(discovery_start, clock)
        diagnostic["discovered"] = False
        diagnostic["outcome"] = OUTCOME_DISCOVERY_ERROR
        return {
            "ok": False,
            "detail": {"error": str(exc)},
            "diagnostic": diagnostic,
        }

    diagnostic["discovery_ms"] = _elapsed_ms(discovery_start, clock)
    diagnostic["discovered"] = discovered

    if not discovered:
        # Never issue a request when discovery failed.
        diagnostic["outcome"] = OUTCOME_DISCOVERY_TIMEOUT
        return {"ok": False, "detail": None, "diagnostic": diagnostic}

    # --- Response: exactly one attempt inside the fixed 10.0 s budget. ---
    response_start = clock()
    try:
        response = request(RESPONSE_TIMEOUT_S)
    except Exception as exc:
        diagnostic["response_ms"] = _elapsed_ms(response_start, clock)
        diagnostic["responded"] = False
        diagnostic["outcome"] = OUTCOME_RESPONSE_ERROR
        return {
            "ok": False,
            "detail": {"error": str(exc)},
            "diagnostic": diagnostic,
        }

    diagnostic["response_ms"] = _elapsed_ms(response_start, clock)

    if response is None:
        diagnostic["responded"] = False
        diagnostic["outcome"] = OUTCOME_RESPONSE_TIMEOUT
        return {"ok": False, "detail": None, "diagnostic": diagnostic}

    parsed = _parse_response(response)
    if parsed is _INVALID_RESPONSE:
        diagnostic["responded"] = True
        diagnostic["outcome"] = OUTCOME_RESPONSE_ERROR
        return {
            "ok": False,
            "detail": {
                "error": (
                    "invalid response shape: expected success:bool and message:str"
                )
            },
            "diagnostic": diagnostic,
        }

    success, message = parsed
    diagnostic["responded"] = True

    # Unchanged acceptance gate: success must be the bool True and the
    # message must be exactly 'unfrozen'.  No retries, no weakening.
    ok = success is True and message == ACCEPTED_MESSAGE
    diagnostic["outcome"] = OUTCOME_SUCCESS if ok else OUTCOME_DENIED

    return {
        "ok": ok,
        "detail": {"success": success, "message": message},
        "diagnostic": diagnostic,
    }
