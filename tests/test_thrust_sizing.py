"""Tests for the thrust-sizing tool.

The numbers asserted here are not arbitrary: the stock x500 hovers at throttle
0.728 in SITL, and the forward model predicts 0.7287 from its motorConstant.
Anything that breaks that agreement breaks the tool's only real promise.
"""

import importlib.util
import math
import re
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parent.parent
MODELS = REPO / "models"


def load_tool():
    spec = importlib.util.spec_from_loader(
        "thrust_sizing",
        importlib.machinery.SourceFileLoader("thrust_sizing", str(REPO / "thrust-sizing")),
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


ts = load_tool()


# ---------------------------------------------------------------- calculator


def test_stock_x500_hover_throttle():
    """T/W 1.69 is what the stock x500 has; 0.728 is what it hovers at."""
    sizing = ts.Sizing(mass=2.0643, thrust_to_weight=1.69, n_rotors=4)
    assert sizing.hover_throttle == pytest.approx(0.7285, abs=1e-3)


def test_stock_x500_motor_constant():
    """Sizing the stock x500 for its own T/W reproduces its shipped constant."""
    stock = 8.54858e-06
    mass, _ = ts.collect_masses(MODELS / "x500_base" / "model.sdf")
    thrust_to_weight = 4 * stock * ts.MAX_ROT_VELOCITY ** 2 / (mass * ts.G)
    sizing = ts.Sizing(mass, thrust_to_weight, 4)
    assert sizing.motor_constant == pytest.approx(stock, rel=1e-9)


def test_max_thrust_matches_requested_ratio():
    sizing = ts.Sizing(mass=25.0, thrust_to_weight=2.0, n_rotors=4)
    assert sizing.max_thrust == pytest.approx(25.0 * ts.G * 2.0)


def test_disc_loading_of_a_25kg_x500():
    sizing = ts.Sizing(mass=25.0, thrust_to_weight=1.69, n_rotors=4)
    loading, _ = sizing.disc_loading(ts.DONOR_PROP_DIAMETER)
    assert loading == pytest.approx(716, abs=1)


@pytest.mark.parametrize("mass, thrust_to_weight, n_rotors", [
    (25.0, 1.0, 4),      # cannot leave the ground
    (25.0, 0.5, 4),
    (25.0, 50.0, 4),     # hover would sit below SIM_GZ_EC_MIN
    (0.0, 2.0, 4),
    (25.0, 2.0, 2),
])
def test_impossible_requests_are_refused(mass, thrust_to_weight, n_rotors):
    with pytest.raises(ts.SizingError):
        ts.Sizing(mass, thrust_to_weight, n_rotors)


def test_total_mass_includes_the_rotor_links():
    mass, parts = ts.collect_masses(MODELS / "x500_base" / "model.sdf")
    assert dict(parts)["base_link"] == 2.0
    assert mass > 2.0
    assert mass == pytest.approx(2.0643, abs=1e-3)


def test_mass_follows_an_include():
    """The x500 wrapper declares no masses of its own."""
    wrapper, _ = ts.collect_masses(MODELS / "x500" / "model.sdf")
    base, _ = ts.collect_masses(MODELS / "x500_base" / "model.sdf")
    assert wrapper == pytest.approx(base)


# ------------------------------------------------------------------ generate


def args_for_generate(tmp_path, mass=25.0, thrust_to_weight=1.69, geometric=False):
    return type("Args", (), dict(
        mass=mass, thrust_to_weight=thrust_to_weight,
        output_dir=str(tmp_path), geometric=geometric))()


def rotor_values(sdf, tag):
    return [float(v) for v in
            re.findall(rf"<{tag}>([^<]*)</{tag}>", Path(sdf).read_text())]


def test_generate_writes_a_loadable_model(tmp_path):
    ts.generate(args_for_generate(tmp_path))
    wrapper = tmp_path / "x500_25kg" / "model.sdf"
    base = tmp_path / "x500_25kg_base" / "model.sdf"
    assert wrapper.is_file() and base.is_file()
    assert (tmp_path / "launch.sh").stat().st_mode & 0o111

    assert ts.find_model(ET.parse(wrapper).getroot()).get("name") == "x500_25kg"
    assert ts.find_model(ET.parse(base).getroot()).get("name") == "x500_25kg_base"
    assert "model://x500_25kg_base" in wrapper.read_text()
    assert "model://x500_base" not in wrapper.read_text()


def test_generated_mass_is_the_mass_you_asked_for(tmp_path):
    ts.generate(args_for_generate(tmp_path, mass=25.0))
    mass, _ = ts.collect_masses(tmp_path / "x500_25kg" / "model.sdf")
    assert mass == pytest.approx(25.0)


def test_generated_rotors_hover_at_the_predicted_throttle(tmp_path):
    ts.generate(args_for_generate(tmp_path, mass=25.0, thrust_to_weight=1.69))
    sdf = tmp_path / "x500_25kg" / "model.sdf"
    constants = set(rotor_values(sdf, "motorConstant"))
    assert len(constants) == 1
    k = constants.pop()

    mass, _ = ts.collect_masses(sdf)
    omega_hover = math.sqrt(mass * ts.G / (4 * k))
    throttle = (omega_hover - ts.EC_MIN) / (ts.EC_MAX - ts.EC_MIN)
    assert throttle == pytest.approx(0.7285, abs=1e-3)


def test_maxrotvelocity_is_pinned(tmp_path):
    ts.generate(args_for_generate(tmp_path, thrust_to_weight=3.0))
    sdf = tmp_path / "x500_25kg" / "model.sdf"
    assert set(rotor_values(sdf, "maxRotVelocity")) == {ts.EC_MAX}


def test_default_scaling_leaves_geometry_and_secondaries_alone(tmp_path):
    """Scaling A is what flew; its guarantee comes from changing nothing else."""
    ts.generate(args_for_generate(tmp_path))
    wrapper = tmp_path / "x500_25kg" / "model.sdf"
    stock = MODELS / "x500" / "model.sdf"
    assert set(rotor_values(wrapper, "momentConstant")) == \
        set(rotor_values(stock, "momentConstant"))
    for tag in ("timeConstantUp", "timeConstantDown", "rotorDragCoefficient",
                "rollingMomentCoefficient"):
        assert set(rotor_values(wrapper, tag)) == set(rotor_values(stock, tag))

    for name in ("rotor_0", "rotor_1", "rotor_2", "rotor_3"):
        assert ts.find_link_pose(tmp_path / "x500_25kg_base" / "model.sdf", name) == \
            ts.find_link_pose(MODELS / "x500_base" / "model.sdf", name)


def test_default_scaling_scales_inertia_with_mass(tmp_path):
    ts.generate(args_for_generate(tmp_path, mass=25.0))
    base = (tmp_path / "x500_25kg_base" / "model.sdf").read_text()
    stock = (MODELS / "x500_base" / "model.sdf").read_text()
    scaled = float(re.search(r"<ixx>([^<]*)</ixx>", base).group(1))
    original = float(re.search(r"<ixx>([^<]*)</ixx>", stock).group(1))
    base_mass = float(re.search(r"<mass>([^<]*)</mass>", base).group(1))
    assert scaled / original == pytest.approx(base_mass / 2.0)


def test_geometric_scaling_also_scales_the_moment_constant(tmp_path):
    """momentConstant is a length. Scale the arms without it and yaw starves."""
    ts.generate(args_for_generate(tmp_path, mass=25.0, geometric=True))
    base = tmp_path / "x500_25kg_base" / "model.sdf"
    arm = ts.find_link_pose(base, "rotor_0")
    stock_arm = ts.find_link_pose(MODELS / "x500_base" / "model.sdf", "rotor_0")
    scale = arm[0] / stock_arm[0]
    assert scale > 1.0

    moment = set(rotor_values(tmp_path / "x500_25kg" / "model.sdf", "momentConstant"))
    assert len(moment) == 1
    assert moment.pop() == pytest.approx(0.016 * scale, rel=1e-4)


def test_generate_refuses_to_overwrite(tmp_path):
    ts.generate(args_for_generate(tmp_path))
    with pytest.raises(ts.SizingError):
        ts.generate(args_for_generate(tmp_path))


# --------------------------------------------------------------------- patch


def args_for_patch(model, thrust_to_weight=2.0, mass=None, output=None,
                   prop_diameter=None):
    return type("Args", (), dict(
        model=str(model), thrust_to_weight=thrust_to_weight, mass=mass,
        output=output, prop_diameter=prop_diameter))()


def test_patch_sizes_thrust_and_backs_up_the_original(tmp_path):
    ts.generate(args_for_generate(tmp_path, mass=25.0, thrust_to_weight=1.69))
    model = tmp_path / "x500_25kg"
    before = set(rotor_values(model / "model.sdf", "motorConstant"))

    ts.patch(args_for_patch(model, thrust_to_weight=2.5))

    after = set(rotor_values(model / "model.sdf", "motorConstant"))
    assert after != before
    assert (model / "model.sdf.bak").is_file()
    assert set(rotor_values(model / "model.sdf.bak", "motorConstant")) == before

    k = after.pop()
    assert 4 * k * ts.EC_MAX ** 2 == pytest.approx(25.0 * ts.G * 2.5)


def test_patch_never_changes_mass_or_inertia(tmp_path):
    ts.generate(args_for_generate(tmp_path, mass=25.0))
    base_before = (tmp_path / "x500_25kg_base" / "model.sdf").read_text()
    ts.patch(args_for_patch(tmp_path / "x500_25kg", thrust_to_weight=3.0))
    assert (tmp_path / "x500_25kg_base" / "model.sdf").read_text() == base_before
    mass, _ = ts.collect_masses(tmp_path / "x500_25kg" / "model.sdf")
    assert mass == pytest.approx(25.0)


def test_patch_to_an_output_leaves_the_source_untouched(tmp_path):
    ts.generate(args_for_generate(tmp_path))
    src = tmp_path / "x500_25kg" / "model.sdf"
    before = src.read_text()
    out = tmp_path / "elsewhere" / "model.sdf"
    ts.patch(args_for_patch(tmp_path / "x500_25kg", thrust_to_weight=2.5,
                            output=str(out)))
    assert src.read_text() == before
    assert out.is_file()
    assert not (tmp_path / "x500_25kg" / "model.sdf.bak").exists()


def test_patch_rejects_a_disagreeing_mass(tmp_path):
    ts.generate(args_for_generate(tmp_path, mass=25.0))
    with pytest.raises(ts.SizingError, match="disagrees"):
        ts.patch(args_for_patch(tmp_path / "x500_25kg", mass=40.0))


@pytest.mark.parametrize("model", [
    "standard_vtol",       # a wing
    "advanced_plane",      # a wing
    "uuv_bluerov2_heavy",  # a hull, and a different motor model
    "rover_ackermann",     # no rotors at all
    "omnicopter",          # rotors, but tilted
])
def test_patch_refuses_anything_that_is_not_a_pure_multirotor(model):
    with pytest.raises(ts.SizingError):
        ts.inspect_multirotor(MODELS / model / "model.sdf")


@pytest.mark.parametrize("model", ["x500", "px4vision"])
def test_patch_accepts_the_stock_multirotors(model):
    assert len(ts.inspect_multirotor(MODELS / model / "model.sdf")) == 4


# ------------------------------------------------------------------ envelope


@pytest.mark.parametrize("thrust_to_weight", [1.2, 1.69, 2.5, 3.0])
def test_the_flown_envelope_warns_about_nothing(thrust_to_weight):
    """Every one of these was flown at 25 kg on stock gains."""
    sizing = ts.Sizing(25.0, thrust_to_weight, 4)
    envelope = [w for w in ts.envelope_warnings(sizing) if "verified envelope" in w]
    assert envelope == []


@pytest.mark.parametrize("thrust_to_weight", [1.1, 4.0])
def test_outside_the_flown_envelope_says_so(thrust_to_weight):
    sizing = ts.Sizing(25.0, thrust_to_weight, 4)
    assert any("verified envelope" in w for w in ts.envelope_warnings(sizing))
