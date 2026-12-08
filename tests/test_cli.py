import json

import pytest

from thrustmix.cli import main


def test_presets(capsys):
    assert main(["presets"]) == 0
    out = capsys.readouterr().out
    assert "bluerov2_heavy" in out and "8 thrusters" in out


def test_show_reports_missing_dof(capsys):
    assert main(["show", "bluerov2"]) == 0
    out = capsys.readouterr().out
    assert "rank 5/6" in out
    assert "no authority in: pitch" in out


def test_solve_table(capsys):
    assert main(["solve", "bluerov2_heavy", "-w", "surge=0.5,yaw=0.1"]) == 0
    out = capsys.readouterr().out
    assert "h_front_right" in out
    assert "requested" in out


def test_solve_json(capsys):
    assert main(["solve", "bluerov2_heavy", "-w", "heave=0.4", "--json"]) == 0
    data = json.loads(capsys.readouterr().out)
    assert data["achieved"]["heave"] == pytest.approx(0.4)
    assert data["saturated"] == []
    assert sum(data["thrust"].values()) == pytest.approx(0.4)


def test_solve_saturated_scale(capsys):
    # a scaled request does not meet the wrench, so the exit code is 3
    assert main(["solve", "bluerov2_heavy", "-w", "surge=20", "--json"]) == 3
    data = json.loads(capsys.readouterr().out)
    assert data["scale"] < 1
    assert data["saturated"]
    # four 45 degree thrusters at +/-1: 4 / sqrt(2) of surge
    assert data["achieved"]["surge"] == pytest.approx(2 * 2 ** 0.5)


def test_unreachable_exit_code(capsys):
    assert main(["solve", "bluerov2", "-w", "pitch=1"]) == 3
    assert "warning" in capsys.readouterr().err


def test_layout_file(tmp_path, capsys):
    p = tmp_path / "l.json"
    p.write_text(
        json.dumps(
            {
                "thrusters": [
                    {"name": "a", "position": [0, 0, 0], "direction": [1, 0, 0]}
                ]
            }
        )
    )
    assert main(["solve", str(p), "-w", "surge=0.5", "--json"]) == 0
    assert json.loads(capsys.readouterr().out)["thrust"] == {"a": 0.5}


@pytest.mark.parametrize(
    "argv",
    [
        ["solve", "nope", "-w", "surge=1"],
        ["solve", "bluerov2", "-w", "spin=1"],
        ["solve", "bluerov2", "-w", "surge"],
        ["solve", "bluerov2", "-w", "surge=abc"],
    ],
)
def test_errors_return_1(argv, capsys):
    assert main(argv) == 1
    assert "thrustmix:" in capsys.readouterr().err


def test_bad_layout_file(tmp_path, capsys):
    p = tmp_path / "bad.json"
    p.write_text("[]")
    assert main(["show", str(p)]) == 1
