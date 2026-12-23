"""Structural optimizer boundaries: candidates/evaluations remain opaque.

This describes the existing generic optimizer interface. Case2 campaign loops
retain their own versioned domain/state/accounting contracts; no adapter is implied.
Sampling and GA search-space methods remain method-specific requirements.
"""
from typing import Protocol, TypeVar, runtime_checkable

CandidateT = TypeVar('CandidateT')
EvaluationT = TypeVar('EvaluationT')


@runtime_checkable
class OptimizationProblem(Protocol[CandidateT, EvaluationT]):
    def evaluate(self, candidate: CandidateT) -> EvaluationT: ...
    def objective_value(self, evaluation: EvaluationT) -> float | None: ...
