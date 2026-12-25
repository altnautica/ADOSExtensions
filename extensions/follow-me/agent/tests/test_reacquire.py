"""Smart re-acquire matching rules."""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any

import pytest

from follow_me.reacquire import (
    CONFIRM_BATCHES,
    MAX_OTHERS,
    Embedding,
    MatchStreak,
    OthersSeen,
    best_candidate,
    blend_template,
    embedding_of,
    required_similarity,
    similarity,
    template_may_update,
)

_COV = ((0.25, 0.0), (0.0, 0.25))


@dataclass
class _Det:
    bbox: Any
    class_label: str = "person"
    confidence: float = 0.9
    track_id: int | None = 30
    attributes: dict[str, Any] | None = field(default=None)


def _det(vec: list[float] | None, *, label: str = "person", model: str = "osnet", x: float = 0.0) -> _Det:
    attrs = None if vec is None else {"embedding": vec, "embedding_model": model}
    return _Det(bbox=x, class_label=label, attributes=attrs)


def _pick(
    dets: list[_Det], template: Embedding | None, gate_d: dict[float, float], **over: Any
) -> Any:
    return best_candidate(
        dets,
        template=template,
        min_similarity=0.75,
        measure=lambda bbox: (float(bbox), 0.0, _COV),
        gate=lambda n, e, cov: gate_d.get(n, 0.0),
        **over,
    )


def test_embedding_is_normalised_and_model_tagged() -> None:
    emb = embedding_of(_det([3.0, 4.0]))
    assert emb is not None and emb.model == "osnet"
    assert abs(emb.vec[0] - 0.6) < 1e-12 and abs(emb.vec[1] - 0.8) < 1e-12
    assert embedding_of(_det(None)) is None
    assert embedding_of(_det([0.0, 0.0])) is None


def test_embeddings_from_different_models_are_not_compared() -> None:
    a = Embedding("osnet", (1.0, 0.0))
    assert similarity(a, Embedding("histogram", (1.0, 0.0))) is None
    assert similarity(a, Embedding("osnet", (1.0, 0.0, 0.0))) is None
    assert similarity(a, Embedding("osnet", (0.0, 1.0))) == 0.0


def test_template_moves_slowly_and_resets_on_model_change() -> None:
    old = Embedding("osnet", (1.0, 0.0))
    mixed = blend_template(old, Embedding("osnet", (0.0, 1.0)))
    assert mixed.vec[0] > 0.9 and mixed.vec[1] > 0.0
    other = Embedding("histogram", (0.0, 1.0))
    assert blend_template(old, other) is other


def test_best_candidate_needs_appearance_and_position() -> None:
    template = Embedding("osnet", (1.0, 0.0, 0.0))
    same = _det([1.0, 0.0, 0.0], x=1.0)
    near_same = _det([0.8, 0.45, 0.0], x=2.0)
    different = _det([0.0, 1.0, 0.0], x=3.0)
    car = _det([1.0, 0.0, 0.0], label="car", x=4.0)
    far = _det([1.0, 0.0, 0.0], x=5.0)
    pick = _pick([near_same, different, car, far, same], template, {5.0: 4.0})
    assert pick is not None and pick.detection is same
    assert _pick([different, car, far], template, {5.0: 4.0}) is None
    # No template (no embeddings ever seen): nothing can be re-acquired.
    assert _pick([same], None, {}) is None


def test_two_lookalikes_inside_the_gate_are_not_relocked() -> None:
    template = Embedding("osnet", (1.0, 0.0, 0.0))
    a = _det([1.0, 0.0, 0.0], x=1.0)
    b = _det([0.99, 0.14, 0.0], x=2.0)
    assert _pick([a, b], template, {}) is None
    # A clearly better match among the in-gate people still re-locks.
    c = _det([0.8, 0.45, 0.0], x=3.0)
    pick = _pick([a, c], template, {})
    assert pick is not None and pick.detection is a


def test_a_template_from_another_model_never_matches() -> None:
    template = Embedding("reid_osnet_x0_25_ados_v1", (1.0, 0.0, 0.0))
    d = _det([1.0, 0.0, 0.0], model="histogram", x=1.0)
    assert _pick([d], template, {}) is None


def test_template_updates_only_on_a_solid_unambiguous_lock() -> None:
    assert template_may_update(lock_state="locked", confidence=0.8, occlusion_hint=None, others_near=0)
    assert not template_may_update(lock_state="uncertain", confidence=0.9, occlusion_hint=None, others_near=0)
    assert not template_may_update(lock_state="locked", confidence=0.4, occlusion_hint=None, others_near=0)
    # Another person overlapping the subject's box: the crop mixes two people.
    assert not template_may_update(lock_state="locked", confidence=0.9, occlusion_hint=None, others_near=1)
    assert not template_may_update(lock_state="locked", confidence=0.9, occlusion_hint=0.5, others_near=0)


def test_the_likeness_asked_for_rises_with_the_time_lost_up_to_a_limit() -> None:
    assert required_similarity(0.75, 0.0) == 0.75
    assert required_similarity(0.75, 10.0) == pytest.approx(0.80)
    assert required_similarity(0.75, 20.0) == pytest.approx(0.85)
    assert required_similarity(0.75, 60.0) == pytest.approx(0.85)
    # Never past what a real match can reach, and never under the setting.
    assert required_similarity(0.95, 60.0) == pytest.approx(0.99)
    assert required_similarity(0.99, 60.0) == 0.99


def test_someone_who_looks_like_another_person_seen_is_not_the_subject() -> None:
    template = Embedding("osnet", (1.0, 0.0, 0.0))
    others = OthersSeen()
    others.add(Embedding("osnet", (0.8, 0.6, 0.0)))
    # Alike enough to the subject on its own, but nearer to the bystander.
    bystander = _det([0.82, 0.57, 0.0])
    assert _pick([bystander], template, {}).detection is bystander
    assert _pick([bystander], template, {}, others=others) is None
    # The subject is nearer to itself than to the bystander.
    assert _pick([_det([0.99, 0.1, 0.0])], template, {}, others=others) is not None
    # Another model's memories compare with nothing.
    colours = OthersSeen()
    colours.add(Embedding("histogram", (0.8, 0.6, 0.0)))
    assert _pick([bystander], template, {}, others=colours) is not None


def test_the_others_seen_are_few_and_each_person_once() -> None:
    others = OthersSeen()
    for _ in range(50):
        others.add(Embedding("osnet", (0.6, 0.8, 0.0)))
    assert len(others._seen) == 1
    for k in range(3 * MAX_OTHERS):
        a = k * 0.4
        others.add(Embedding("osnet", (math.cos(a), math.sin(a), 0.0)))
    assert len(others._seen) <= MAX_OTHERS


def test_an_untracked_box_or_a_track_the_operator_turned_down_never_matches() -> None:
    template = Embedding("osnet", (1.0, 0.0, 0.0))
    d = _det([1.0, 0.0, 0.0])
    assert _pick([d], template, {}).track_id == 30
    assert _pick([d], template, {}, rejected={30}) is None
    d.track_id = None
    assert _pick([d], template, {}) is None


def test_a_match_takes_batches_in_a_row_of_one_track() -> None:
    streak = MatchStreak()
    assert CONFIRM_BATCHES == 3
    assert [streak.note(t) for t in (30, 30, 30, 30)] == [False, False, True, True]
    # Another person, or nobody, starts the count over.
    assert [streak.note(t) for t in (31, 31, 30, 30, None, 30, 30, 30)] == [
        False, False, False, False, False, False, False, True,
    ]
