"""Removing metadata must preserve all other bytes, including Windows newlines."""

import pytest

from tools.audit_heading_source_epoch import without_epoch_metadata


@pytest.mark.parametrize("ending", [b"\r\n", b"\n"])
def test_removing_epoch_preserves_other_fields_and_exact_line_ending(ending):
    first = b'{"heading_fix": 0.123, "heading_sensor_epoch": "epoch", "state": [0.0, 1e-09]}'
    second = b'{"heading_fix": null, "heading_sensor_epoch": null, "state": [0.0, 1e-09]}'
    expected = (
        b'{"heading_fix": 0.123, "state": [0.0, 1e-09]}'
        + ending
        + b'{"heading_fix": null, "state": [0.0, 1e-09]}'
        + ending
    )
    assert without_epoch_metadata(first + ending + second + ending) == expected


def test_missing_metadata_is_an_error_instead_of_silently_accepting_legacy():
    with pytest.raises(KeyError):
        without_epoch_metadata(b'{"heading_fix": 0.0, "state": []}\r\n')
