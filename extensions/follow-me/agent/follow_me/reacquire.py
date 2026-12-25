"""Smart re-acquire: the candidate match and the appearance template.

While a lost subject is being recovered (see :mod:`follow_me.recovery`),
each new detection batch is checked for a ``person`` that both

* looks like the subject: cosine similarity of its re-identification
  embedding to the stored template at least :func:`required_similarity`
  (``reacquire_min_similarity``, more the longer the subject has been gone),
  clearly ahead of any other look-alike in the gate, and no nearer to one of
  the other people seen while the subject was locked (:class:`OthersSeen`),
  and
* is where the subject should be: Mahalanobis distance from the filter's
  prediction <= 3, measurement covariance included.

One track that is the best such candidate in :data:`CONFIRM_BATCHES` batches
in a row (:class:`MatchStreak`) is designated with the vision engine — an
explicit, announced ``follow.reacquired`` designate, never a silent re-lock.
On the engine's colour histogram alone, which tells two people in like clothes
apart badly, that holds for the first :data:`COLOUR_ONLY_MAX_S` after the loss;
later the operator is asked to confirm the match.

Without embeddings on the detection stream (no re-id model and no histogram
fallback in the engine) no candidate can pass the appearance test, so the
recovery searches and then holds for the operator exactly like strict mode,
just later.
"""

from __future__ import annotations

import math
from collections import deque
from collections.abc import Callable, Container, Iterable
from dataclasses import dataclass
from typing import Any

# The Mahalanobis gate: a 3-sigma ellipse around the prediction.
MAX_MAHALANOBIS = 3.0
# How much a fresh embedding of the locked subject moves the template. Slow,
# so a few frames of partial occlusion do not drag it toward the occluder.
TEMPLATE_ALPHA = 0.1
# The cosine lead the best in-gate candidate needs over the runner-up. Two
# people closer than this look alike, and neither is re-locked.
MIN_MARGIN = 0.08
# The similarity asked for rises with the time since the loss, up to this much:
# the longer the gap, the wider the circle of people who can have walked in.
SIMILARITY_RISE_PER_S = 0.005
SIMILARITY_RISE_MAX = 0.10
_SIMILARITY_CAP = 0.99
# Batches in a row the same track has to be the best match in.
CONFIRM_BATCHES = 3
# The engine's model-free descriptor, and how long after a loss a match on it
# alone is followed without asking the operator.
COLOUR_MODEL = "histogram"
COLOUR_ONLY_MAX_S = 3.0
# How many other people are remembered, and how alike two of their embeddings
# are taken for one person's.
MAX_OTHERS = 16
SAME_PERSON_SIMILARITY = 0.95
# A fresh embedding moves the template only from a sighting at least this
# confident, with less than this much of the subject hidden, and with no
# other person's box overlapping the subject's by more than OVERLAP_IOU.
SOLID_LOCK_MIN_CONF = 0.6
MAX_OCCLUSION_HINT = 0.3
OVERLAP_IOU = 0.1

PERSON = "person"

Cov2 = tuple[tuple[float, float], tuple[float, float]]


@dataclass(frozen=True)
class Embedding:
    """An L2-normalised appearance embedding and the model that made it.
    Embeddings from different models are never compared."""

    model: str
    vec: tuple[float, ...]


def _normalised(vec: Iterable[float]) -> tuple[float, ...] | None:
    v = tuple(float(x) for x in vec)
    n = math.sqrt(sum(x * x for x in v))
    if not v or n <= 1e-9 or not math.isfinite(n):
        return None
    return tuple(x / n for x in v)


def embedding_of(detection: Any) -> Embedding | None:
    """The embedding the engine attached to a detection
    (``attributes.embedding`` + ``attributes.embedding_model``), or ``None``."""
    attrs = getattr(detection, "attributes", None)
    if not isinstance(attrs, dict):
        return None
    raw = attrs.get("embedding")
    model = attrs.get("embedding_model")
    if not isinstance(raw, (list, tuple)) or not isinstance(model, str):
        return None
    try:
        vec = _normalised(raw)
    except (TypeError, ValueError):
        return None
    if vec is None:
        return None
    return Embedding(model=model, vec=vec)


def similarity(a: Embedding, b: Embedding) -> float | None:
    """Cosine similarity, or ``None`` when the embeddings are not comparable."""
    if a.model != b.model or len(a.vec) != len(b.vec):
        return None
    return sum(x * y for x, y in zip(a.vec, b.vec))


def blend_template(old: Embedding | None, new: Embedding) -> Embedding:
    """Move the subject template toward a fresh embedding of the locked
    subject. A model change replaces the template outright."""
    if old is None or old.model != new.model or len(old.vec) != len(new.vec):
        return new
    mixed = _normalised(
        (1.0 - TEMPLATE_ALPHA) * a + TEMPLATE_ALPHA * b
        for a, b in zip(old.vec, new.vec)
    )
    return old if mixed is None else Embedding(model=old.model, vec=mixed)


def template_may_update(
    *, lock_state: str, confidence: float, occlusion_hint: float | None, others_near: int
) -> bool:
    """Blend a fresh embedding into the subject template only while the lock is
    solid: locked, confident, and no other person's box overlaps the subject's."""
    if lock_state != "locked" or confidence < SOLID_LOCK_MIN_CONF or others_near > 0:
        return False
    return occlusion_hint is None or occlusion_hint < MAX_OCCLUSION_HINT


def box_iou(a: Any, b: Any) -> float:
    """Intersection over union of two ``x, y, width, height`` boxes."""
    ix = max(0.0, min(a.x + a.width, b.x + b.width) - max(a.x, b.x))
    iy = max(0.0, min(a.y + a.height, b.y + b.height) - max(a.y, b.y))
    inter = ix * iy
    union = a.width * a.height + b.width * b.height - inter
    return inter / union if union > 0.0 else 0.0



def required_similarity(min_similarity: float, lost_for_s: float) -> float:
    """The similarity a candidate needs ``lost_for_s`` after the loss."""
    rise = min(SIMILARITY_RISE_MAX, SIMILARITY_RISE_PER_S * max(0.0, lost_for_s))
    return max(min_similarity, min(_SIMILARITY_CAP, min_similarity + rise))


class OthersSeen:
    """The looks of the other people seen while the subject was locked."""

    __slots__ = ("_seen",)

    def __init__(self) -> None:
        self._seen: deque[Embedding] = deque(maxlen=MAX_OTHERS)

    def clear(self) -> None:
        self._seen.clear()

    def add(self, embedding: Embedding) -> None:
        """Remember one other person, or refresh the one it looks like."""
        for i, known in enumerate(self._seen):
            if (similarity(known, embedding) or 0.0) >= SAME_PERSON_SIMILARITY:
                self._seen[i] = blend_template(known, embedding)
                return
        self._seen.append(embedding)

    def nearest(self, embedding: Embedding) -> float:
        """How much ``embedding`` looks like the nearest of them; -1 with none
        to compare with."""
        return max((s for o in self._seen if (s := similarity(o, embedding)) is not None), default=-1.0)


@dataclass(frozen=True)
class Candidate:
    """A tracked detection that passed both the appearance and the position
    gate."""

    detection: Any
    track_id: int
    model: str
    similarity: float
    mahalanobis: float
    north_m: float
    east_m: float
    covariance: Cov2


class MatchStreak:
    """How many batches in a row the same track was the best match in."""

    __slots__ = ("_track", "_count")

    def __init__(self) -> None:
        self._track: int | None = None
        self._count = 0

    def note(self, track_id: int | None) -> bool:
        """Count a batch whose best match is ``track_id`` (``None``: nobody);
        whether the match is confirmed."""
        self._count = self._count + 1 if track_id is not None and track_id == self._track else 1
        self._track = track_id
        return track_id is not None and self._count >= CONFIRM_BATCHES


def best_candidate(
    detections: Iterable[Any],
    *,
    template: Embedding | None,
    min_similarity: float,
    measure: Callable[[Any], tuple[float, float, Cov2] | None],
    gate: Callable[[float, float, Cov2], float | None],
    others: OthersSeen | None = None,
    rejected: Container[int] = (),
    min_margin: float = MIN_MARGIN,
) -> Candidate | None:
    """The most similar tracked ``person`` inside both gates, or ``None``.

    ``measure(bbox)`` resolves a box to an absolute north/east position and
    its covariance; ``gate(n, e, cov)`` is the Mahalanobis distance from the
    prediction. When the runner-up inside both gates is within ``min_margin``
    cosine of the best, the match is ambiguous and there is none. A person at
    least as like one of ``others`` as the template is one of them, and the
    tracks in ``rejected`` are nobody's match.
    """
    if template is None:
        return None
    found: list[Candidate] = []
    for det in detections:
        if getattr(det, "class_label", None) != PERSON:
            continue
        bbox = getattr(det, "bbox", None)
        track_id = getattr(det, "track_id", None)
        if bbox is None or track_id is None or track_id in rejected:
            continue
        emb = embedding_of(det)
        if emb is None:
            continue
        sim = similarity(template, emb)
        if sim is None or sim < min_similarity:
            continue
        if others is not None and others.nearest(emb) >= sim:
            continue
        fix = measure(bbox)
        if fix is None:
            continue
        north, east, cov = fix
        d = gate(north, east, cov)
        if d is None or d > MAX_MAHALANOBIS:
            continue
        found.append(Candidate(det, int(track_id), emb.model, sim, d, north, east, cov))
    if not found:
        return None
    found.sort(key=lambda c: c.similarity, reverse=True)
    if len(found) >= 2 and found[0].similarity - found[1].similarity < min_margin:
        return None
    return found[0]


__all__ = [
    "COLOUR_MODEL",
    "COLOUR_ONLY_MAX_S",
    "CONFIRM_BATCHES",
    "MAX_MAHALANOBIS",
    "MIN_MARGIN",
    "OVERLAP_IOU",
    "SOLID_LOCK_MIN_CONF",
    "Candidate",
    "Embedding",
    "MatchStreak",
    "OthersSeen",
    "best_candidate",
    "blend_template",
    "box_iou",
    "embedding_of",
    "required_similarity",
    "similarity",
    "template_may_update",
]
