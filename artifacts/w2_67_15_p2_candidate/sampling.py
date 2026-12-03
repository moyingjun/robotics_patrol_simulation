"""P2-D: deterministic sampling of candidate slots.

The draw itself is the frozen P1 ``w213b_sha256_v1`` algorithm (rejection-
sampled SHA-256 counter stream, population in UTF-8 byte order), reached via
the geometry candidate's ``sample_candidates`` delegate — no second sampling
implementation lives here.

This module adds the request-level rules the P1 kernel does not own:

* ``mode COUNT``       — ``count`` is used directly (1..population).
* ``mode PROPORTION``  — ``count = floor(population * numerator / denominator)``
                         with the rule *stated in the sampling document*; a
                         resolved count of 0 is an explicit
                         ``INSUFFICIENT_PROPORTION`` error, never a silent
                         bump to 1 (that would misrepresent the request).
* Same request + same population => byte-identical sampling document.
"""

from __future__ import annotations

from typing import Mapping, Sequence

from _upstream import region_geometry as rg
from diagnostics import PlanError

MODE_COUNT = "COUNT"
MODE_PROPORTION = "PROPORTION"
ALGORITHM = "w213b_sha256_v1"


def _seed(spec: Mapping, field: str) -> str:
    seed = spec.get("seed_u64")
    if not isinstance(seed, str) or not seed.isdigit():
        raise PlanError("SEED_INVALID", "seed_u64 must be a decimal string", f"{field}/seed_u64")
    if len(seed) > 1 and seed[0] == "0":
        raise PlanError("SEED_LEADING_ZERO", "seed_u64 must not have leading zeros",
                        f"{field}/seed_u64")
    if int(seed) > 2**64 - 1:
        raise PlanError("SEED_RANGE", "seed_u64 must be in [0, 2^64-1]", f"{field}/seed_u64")
    return seed


def _replacement(spec: Mapping, field: str) -> bool:
    replacement = spec.get("replacement", False)
    if not isinstance(replacement, bool):
        raise PlanError("REPLACEMENT_SHAPE", "replacement must be a boolean", f"{field}/replacement")
    return replacement


def resolve_count(spec: Mapping, population_size: int, *, field: str = "/sample") -> tuple:
    """Resolve the sample spec to ``(mode, count, resolved_document)``."""
    mode = spec.get("mode", MODE_COUNT)
    seed = _seed(spec, field)
    replacement = _replacement(spec, field)

    if mode == MODE_COUNT:
        count = spec.get("count")
        if isinstance(count, bool) or not isinstance(count, int) or count < 1:
            raise PlanError("COUNT_RANGE", "COUNT needs an integer count >= 1", f"{field}/count")
        if count > population_size:
            raise PlanError("INSUFFICIENT_POPULATION",
                            f"requested {count} samples from {population_size} candidates",
                            f"{field}/count")
        document = {"mode": MODE_COUNT, "count": count}
    elif mode == MODE_PROPORTION:
        numerator = spec.get("numerator")
        denominator = spec.get("denominator")
        for value, name in ((numerator, "numerator"), (denominator, "denominator")):
            if isinstance(value, bool) or not isinstance(value, int) or value < 1:
                raise PlanError("PROPORTION_SHAPE",
                                f"PROPORTION needs a positive integer {name}", f"{field}/{name}")
        if numerator > denominator:
            raise PlanError("PROPORTION_RANGE",
                            "numerator must not exceed denominator", f"{field}/numerator")
        count = (population_size * numerator) // denominator
        if count < 1:
            raise PlanError("INSUFFICIENT_PROPORTION",
                            f"floor({population_size} * {numerator}/{denominator}) = 0 — "
                            f"the population is too small for this proportion",
                            f"{field}/numerator")
        document = {"mode": MODE_PROPORTION, "numerator": numerator,
                    "denominator": denominator,
                    "rule": "count = floor(population * numerator / denominator)"}
    else:
        raise PlanError("SAMPLE_MODE_INVALID",
                        f"sample.mode must be COUNT or PROPORTION, got {mode!r}",
                        f"{field}/mode")
    return mode, count, document


def sample(population: Sequence[str], spec: Mapping, *, field: str = "/sample") -> dict:
    """Draw occurrences for ``population`` (deduplicated, UTF-8 byte order).

    Delegates the draw to the frozen w213b implementation and extends its
    document with the resolved request (mode, proportion rule, resolved count)
    so the audit trail shows exactly how many samples the request produced.
    """
    ordered = sorted(set(population), key=lambda item: item.encode("utf-8"))
    mode, count, request_document = resolve_count(spec, len(ordered), field=field)
    try:
        result = rg.sample_candidates(population=ordered,
                                      seed_u64=_seed(spec, field),
                                      count=count,
                                      replacement=_replacement(spec, field))
    except rg.RegionError as error:
        raise PlanError(error.code, error.message, error.field or field) from None
    return {**request_document,
            "algorithm": result["algorithm"],
            "seed_u64": result["seed_u64"],
            "replacement": result["replacement"],
            "population": result["population"],
            "population_digest": result["population_digest"],
            "resolved_count": count,
            "selected_count": result["selected_count"],
            "occurrences": result["occurrences"]}
