#!/usr/bin/env python3
# coding: utf-8
"""Utilities for detection message parsing."""

from typing import Optional


def extract_class_id_and_score(det) -> Optional[tuple[int, Optional[float]]]:
    class_id_raw = None
    score = None
    if det.results:
        class_id_raw = det.results[0].hypothesis.class_id
        score = det.results[0].hypothesis.score
    elif det.id:
        class_id_raw = det.id

    try:
        return int(class_id_raw), score
    except (TypeError, ValueError):
        return None
