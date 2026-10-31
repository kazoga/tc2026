import importlib.util
from pathlib import Path
import pytest

spec=importlib.util.spec_from_file_location('loop_candidates',Path(__file__).parents[1]/'pipeline/loop_candidates.py')
module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)


def test_recording_endpoint_is_searched_even_when_between_stride_samples():
    indices=module.candidate_keyframes([0]*248,4)
    assert 247 in indices
    assert set(range(0,248,4)) <= set(indices)


def test_segment_boundaries_are_preserved():
    assert module.candidate_keyframes([0,0,0,1,1,1],4)==[0,2,3,4,5]
    assert module.candidate_keyframes([],4)==[]
    assert module.candidate_keyframes([0],4)==[0]
    with pytest.raises(ValueError):module.candidate_keyframes([0],0)
