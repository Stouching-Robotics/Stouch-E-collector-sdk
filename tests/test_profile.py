"""A1: which device combinations are allowed."""
import pytest

from collector.core.profile import CombinationError, Profile, Settings, validate_combination
from collector.devices.sim import SimModule, SimSource


def specs(*devices):
    return [d.spec for d in devices]


def test_single_module_alone():
    plan = validate_combination(specs(SimModule("left")))
    assert plan == {"has_source": False, "source_type": None,
                    "module_type": "sim_module", "module_count": 1}


def test_ego_alone():
    assert validate_combination(specs(SimSource()))["has_source"] is True


def test_ego_plus_one_and_two_of_same_type():
    validate_combination(specs(SimSource(), SimModule("left")))
    plan = validate_combination(specs(SimSource(), SimModule("left"), SimModule("right")))
    assert plan["module_count"] == 2


def test_two_modules_without_ego_allowed_when_standalone():
    validate_combination(specs(SimModule("left"), SimModule("right")))


def test_three_of_one_type_rejected():
    with pytest.raises(CombinationError, match="at most 2"):
        validate_combination(specs(SimSource(), SimModule("a"), SimModule("b"), SimModule("c")))


def test_mixed_types_rejected():
    with pytest.raises(CombinationError, match="mixed"):
        validate_combination(specs(SimSource(), SimModule("a"),
                                   SimModule("b", type_name="other")))


def test_two_sources_rejected():
    with pytest.raises(CombinationError, match="one sync source"):
        validate_combination(specs(SimSource("a"), SimSource("b", stream="b/x")))


def test_non_standalone_module_needs_ego():
    wrist = SimModule("wrist", standalone=False)
    with pytest.raises(CombinationError, match="cannot record without ego"):
        validate_combination(specs(wrist))
    validate_combination(specs(SimSource(), wrist))


def test_empty_rejected():
    with pytest.raises(CombinationError):
        validate_combination([])


@pytest.mark.parametrize('gloves,wrists',[(1,1),(1,2),(2,1),(2,2)])
def test_ego_gloves_and_wrist_cameras_are_an_explicit_supported_combination(gloves,wrists):
    from collector.core.device import DeviceSpec
    source=DeviceSpec(type='ego_yctc',streams=(),standalone=True,sync='source')
    modules=[DeviceSpec(type=kind,streams=(),standalone=False,sync='none',max_count=2)
             for kind,count in [('glove',gloves),('decxin',wrists)] for _ in range(count)]
    plan=validate_combination([source,*modules])
    assert plan['module_type']=='wrist_capture' and plan['module_count']==gloves+wrists
    with pytest.raises(CombinationError):validate_combination(modules)
    with pytest.raises(CombinationError):validate_combination([source,*modules,source])


@pytest.mark.parametrize('kind',['glove','decxin'])
def test_wrist_system_keeps_per_type_device_limit(kind):
    from collector.core.device import DeviceSpec
    source=DeviceSpec(type='ego_yctc',streams=(),standalone=True,sync='source')
    modules=[DeviceSpec(type=kind,streams=(),standalone=False,sync='none',max_count=2) for _ in range(3)]
    other='decxin' if kind=='glove' else 'glove'
    modules.append(DeviceSpec(type=other,streams=(),standalone=False,sync='none',max_count=2))
    with pytest.raises(CombinationError,match='at most 2'):validate_combination([source,*modules])


def test_profile_parsing_and_validation():
    profile = Profile.from_dict({
        "devices": [{"type": "sim_source", "name": "ego"},
                    {"type": "sim_module", "name": "left", "options": {"hz": 50}}],
        "settings": {"queue_capacity": 64}})
    assert [e.name for e in profile.devices] == ["ego", "left"]
    assert profile.settings.queue_capacity == 64
    with pytest.raises(ValueError, match="unique"):
        Profile.from_dict({"devices": [{"type": "sim_module", "name": "x"},
                                       {"type": "sim_module", "name": "x"}]})
    with pytest.raises(ValueError, match="unknown profile keys"):
        Profile.from_dict({"devices": [], "extra": 1})
    with pytest.raises(ValueError):
        Settings(queue_capacity=1).validate()
