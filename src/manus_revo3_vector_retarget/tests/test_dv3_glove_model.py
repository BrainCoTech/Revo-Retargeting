"""The bundled DV3 glove model is the RevoHuman default and loads for both hands."""
import numpy as np
import pytest

from retarget_v2.revohuman_hand import GloveKinematics, default_description_dir


def test_default_is_bundled_dv3(monkeypatch):
    monkeypatch.delenv("REVOHUMAN_GLOVE_DESCRIPTION", raising=False)
    path = default_description_dir()
    assert path.name == "revohuman_dv3_description"
    assert [p.name for p in (path/"urdf").glob("*.urdf")] == ["dv3_ptv_sanitized_standalone.urdf"]


def test_env_override(monkeypatch, tmp_path):
    (tmp_path/"urdf").mkdir()
    (tmp_path/"meshes").mkdir()
    monkeypatch.setenv("REVOHUMAN_GLOVE_DESCRIPTION", str(tmp_path))
    assert default_description_dir() == tmp_path


@pytest.mark.parametrize("side", ("left", "right"))
def test_dv3_loads_and_mirrors(side, monkeypatch):
    monkeypatch.delenv("REVOHUMAN_GLOVE_DESCRIPTION", raising=False)
    glove = GloveKinematics(default_description_dir(), hand_side=side)
    points = glove.landmarks({name: 0. for name in glove.joint_names})
    assert set(points) >= {f"{f}_Tip" for f in ("thumb", "index", "middle", "ring", "pinky")}
    assert all(np.isfinite(v).all() for v in points.values())
    # DV3 thumb flexion axis is 30 deg off DV1's (DV1: about +y tilted toward +z).
    axis = glove._joints[f"{side}_thumb_PIP_joint"]["axis"]
    assert abs(abs(axis[0]) - .5) < 1e-6 and abs(abs(axis[1]) - np.sqrt(3)/2) < 1e-6


def test_description_lookup_precedence_and_ament(monkeypatch, tmp_path):
    from retarget_v2 import paths
    source = tmp_path/"src/brainco_description/revohuman_dv3_description"
    explicit, env, installed = (tmp_path/name for name in ("explicit", "environment", "installed"))
    for directory in (source, explicit, env, installed):
        (directory/"urdf").mkdir(parents=True)
        (directory/"meshes").mkdir()
    monkeypatch.setattr(paths, "workspace_root", lambda: tmp_path)
    calls = []
    monkeypatch.setattr(paths, "package_share", lambda name: (calls.append(name), installed)[1])
    monkeypatch.setenv("REVOHUMAN_GLOVE_DESCRIPTION", str(env))
    assert default_description_dir(explicit) == explicit
    assert default_description_dir() == env
    monkeypatch.delenv("REVOHUMAN_GLOVE_DESCRIPTION")
    assert default_description_dir() == source and not calls
    monkeypatch.setattr(paths, "workspace_root", lambda: None)
    assert default_description_dir() == installed
    assert calls == ["revohuman_dv3_description"]


@pytest.mark.parametrize("override", (True, False))
def test_missing_description_explains_configuration(monkeypatch, tmp_path, override):
    from retarget_v2 import paths
    monkeypatch.delenv("REVOHUMAN_GLOVE_DESCRIPTION", raising=False)
    monkeypatch.setattr(paths, "workspace_root", lambda: None)
    def absent(name):
        raise LookupError(name)
    monkeypatch.setattr(paths, "package_share", absent)
    with pytest.raises(RuntimeError, match="--revohuman-description.*REVOHUMAN_GLOVE_DESCRIPTION"):
        default_description_dir(tmp_path/"absent" if override else None)
